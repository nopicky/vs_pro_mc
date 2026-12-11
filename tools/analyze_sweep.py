# -*- coding: utf-8 -*-
"""送纸机主轴注入扫频 -> 从轴速度跟随 Bode（H = 从轴速度 / 主轴速度）

用法:
    python analyze_sweep.py "扫频-2s.csv" --dwell 2
    python analyze_sweep.py "扫频-2s.csv" --dwell 2 --window 45.80 45.85 --window-f 60
    python analyze_sweep.py "扫频-2s.csv" --freqs 0.5,1,2,4,20,60,120   # 频率已知时更稳

原理（为什么不用 Welch/FFT）:
    每个频点驻留 dwell 秒，激励是**单频**正弦。能量全在一条谱线上，
    直接对已知频率做最小二乘基波拟合最稳：
        y(t) = c0 + a·cos(wt) + b·sin(wt)      →  A=|a+jb|,  φ=atan2(b,a)
    复幅值（e^{jwt} 约定）= A·e^{-jφ}，于是
        H = (A_s/A_m)·e^{-j(φ_s-φ_m)}   → 幅值比 = A_s/A_m，相位 = φ_m-φ_s（滞后为负）
    R² 衡量该频点拟合质量（波形失真/噪声/跳变会把它拉低），<0.95 画空心点。
"""
import argparse
import os
import sys

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import FixedLocator, NullFormatter, FuncFormatter

plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import scope_bode as sb

HERE = os.path.dirname(os.path.abspath(__file__))
MM_PER_REV = 195.349
DEFAULT_SCALE = 8388608 / MM_PER_REV          # 23bit 编码器 units/mm

AXES = [('Velocity_actual_value_5', 'Servo5'),
        ('Velocity_actual_value_6', 'Servo6'),
        ('Velocity_actual_value_7', 'Servo7'),
        ('Velocity_actual_value_8', 'Servo8')]
COLORS = ['#1f77b4', '#ff7f0e', '#9467bd', '#2ca02c']


def fit_at(t, y, f):
    """最小二乘基波拟合 -> (A, φ_rad, R²)，y = c0 + A·cos(wt − φ)"""
    w = 2 * np.pi * f
    M = np.column_stack([np.ones_like(t), np.cos(w * t), np.sin(w * t)])
    coef, *_ = np.linalg.lstsq(M, y, rcond=None)
    yhat = M @ coef
    r2 = 1 - np.sum((y - yhat) ** 2) / (np.sum((y - y.mean()) ** 2) + 1e-30)
    return float(np.hypot(coef[1], coef[2])), float(np.arctan2(coef[2], coef[1])), float(r2)


def detect_freq(t, y):
    """FFT 峰值粗估频率"""
    dt = np.median(np.diff(t))
    yc = y - y.mean()
    Y = np.abs(np.fft.rfft(yc * np.hanning(len(yc))))
    fr = np.fft.rfftfreq(len(yc), dt)
    return float(fr[int(np.argmax(Y[1:])) + 1])


def refine_freq(t, y, f0, span=0.12):
    """在 f0 附近按 R² 最大化细化（粗扫 + 抛物插值）"""
    lo, hi = max(0.05, f0 * (1 - span)), f0 * (1 + span)
    grid = np.linspace(lo, hi, 81)
    r2 = np.array([fit_at(t, y, g)[2] for g in grid])
    k = int(np.argmax(r2))
    if 0 < k < len(grid) - 1:
        y0, y1, y2 = r2[k - 1], r2[k], r2[k + 1]
        den = y0 - 2 * y1 + y2
        if abs(den) > 1e-15:
            d = 0.5 * (y0 - y2) / den
            return float(grid[k] + d * (grid[1] - grid[0]))
    return float(grid[k])


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('csv')
    ap.add_argument('--dwell', type=float, default=2.0, help='每频点驻留秒数')
    ap.add_argument('--margin', type=float, default=0.12, help='每段两端丢弃秒数（滤掉换频瞬态）')
    ap.add_argument('--freqs', default='', help='已知频点表 逗号分隔；留空=自动识别')
    ap.add_argument('--fmin', type=float, default=0.4)
    ap.add_argument('--fmax', type=float, default=200.0)
    ap.add_argument('--amp-min', type=float, default=30.0, help='主轴基波幅值低于此值视为基线档跳过 [mm/s]')
    ap.add_argument('--out', default=os.path.join(HERE, 'out'))
    ap.add_argument('--window', nargs=2, type=float, help='时域窗口 t1 t2 [s]')
    ap.add_argument('--window-f', type=float, help='时域窗口标注频率 [Hz]')
    ap.add_argument('--scale', type=float, default=DEFAULT_SCALE)
    args = ap.parse_args()
    os.makedirs(args.out, exist_ok=True)

    chans = ['FeedMasterVelMmS'] + [a[0] for a in AXES]
    df = sb.load_scope(args.csv, chans, cache_dir=os.path.join(HERE, 'cache'))
    tm = df.index.values
    vm = df['FeedMasterVelMmS'].values.astype(float)
    dur = tm[-1]

    # 从轴速度 -> mm/s；同时体检有效性
    slaves, bad = {}, []
    for col, name in AXES:
        raw = df[col].values.astype(float)
        ok = np.isfinite(raw) & (np.abs(raw) > 1)
        cover = ok.sum() / len(raw)
        if cover < 0.5:
            bad.append((name, cover, tm[ok][-1] if ok.any() else 0))
            print(f'  ! {name} 有效样本仅 {cover*100:.0f}%（到 {tm[ok][-1]:.2f}s 为止），不参与 Bode')
            continue
        s = np.median(vm[ok]) / np.median(raw[ok])          # 自校准 units -> mm/s
        slaves[name] = raw * s

    # 分段
    edges = np.arange(0.0, dur + 1e-9, args.dwell)
    segs = [(edges[i], edges[i + 1]) for i in range(len(edges) - 1)]
    ftab = [float(x) for x in args.freqs.split(',') if x.strip()] if args.freqs else None
    if ftab:
        segs = segs[1:1 + len(ftab)]

    rows = []
    for i, (a, b) in enumerate(segs):
        mm = (tm >= a + args.margin) & (tm <= b - args.margin)
        if mm.sum() < 40:
            continue
        t_seg, v_seg = tm[mm], vm[mm]
        f = ftab[i] if ftab else refine_freq(t_seg, v_seg, detect_freq(t_seg, v_seg))
        Am, pm, r2m = fit_at(t_seg, v_seg, f)
        if Am < args.amp_min or not (args.fmin <= f <= args.fmax):
            print(f'  跳过 {a:6.2f}~{b:6.2f}s  f={f:7.3f}Hz  主轴基波={Am:6.1f} (基线档)')
            continue
        row = dict(t0=a, f=f, A_master=Am, r2_master=r2m)
        for col, name in AXES:
            if name not in slaves:
                continue
            y = slaves[name][mm]
            ok = np.isfinite(y)
            if ok.sum() < 20:
                continue
            As, ps, r2s = fit_at(t_seg[ok], y[ok], f)
            dphi = np.degrees(np.angle(np.exp(1j * (pm - ps))))   # 缠回 ±180
            row[name] = (As / Am, dphi, r2s)                      # 相位：滞后为负
        rows.append(row)

    print(f'\n{"f[Hz]":>8} {"Am":>6} | ' + ' | '.join(f'{n:^22}' for _, n in AXES))
    print(f'{"":>8} {"":>6} | ' + ' | '.join(f'{"dB":>6}{"deg":>7}{"R2":>7}' for _, n in AXES))
    for r in rows:
        s = f'{r["f"]:8.3f} {r["A_master"]:6.0f} | '
        cells = []
        for _, n in AXES:
            if n in r:
                g, p, r2 = r[n]
                cells.append(f'{20*np.log10(g):6.2f}{p:7.1f}{r2:7.3f}')
            else:
                cells.append(f'{"—":>20}')
        print(s + ' | '.join(cells))

    # ---------------- Bode
    fr = np.array([r['f'] for r in rows])
    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10.8, 7.4), sharex=True,
                                   gridspec_kw=dict(height_ratios=[1, 1], hspace=0.1))
    for k, (col, name) in enumerate(AXES):
        if not any(name in r for r in rows):
            continue
        rr = [r for r in rows if name in r]
        f = np.array([r['f'] for r in rr])
        g = np.array([r[name][0] for r in rr])
        p = np.array([r[name][1] for r in rr])
        r2 = np.array([r[name][2] for r in rr])
        good = r2 >= 0.95
        for ax, yv in ((ax1, 20 * np.log10(g)), (ax2, p)):
            ax.plot(f, yv, '-', color=COLORS[k], lw=1.2, alpha=.9, label=name)
            ax.plot(f[good], yv[good], 'o', color=COLORS[k], ms=4)
            if (~good).any():
                ax.plot(f[~good], yv[~good], 'o', mfc='white', color=COLORS[k], ms=5, mew=1.2)
        # -3dB 点（只在 R²>=0.95 的可靠点上找，避免标到谐振毛刺上）
        rel = r2 >= 0.95
        below = np.where(rel & (20 * np.log10(g) <= -3))[0]
        if len(below):
            i = below[0]
            ax1.annotate(f'{name} −3dB @{f[i]:.0f}Hz', (f[i], -3), fontsize=7,
                         color=COLORS[k], xytext=(4, -10), textcoords='offset points')
        # -45° / -90° 参考线交点（相位带宽）
        for lim, txt in ((-45, '−45°'), (-90, '−90°')):
            c = np.where(rel & (p <= lim))[0]
            if len(c):
                i = c[0]
                ax2.annotate(f'{f[i]:.0f}Hz', (f[i], lim), fontsize=6.5, color=COLORS[k],
                             xytext=(3, 3), textcoords='offset points')

    # ---- 低频相位斜率 -> 等效延迟（最关键的定量结论）
    taus = {}
    for k, (col, name) in enumerate(AXES):
        rr = [r for r in rows if name in r and r['f'] <= 20 and r[name][2] >= 0.95]
        if len(rr) < 3:
            continue
        fr_ = np.array([r['f'] for r in rr])
        ph_ = np.array([r[name][1] for r in rr])
        A = np.column_stack([np.ones_like(fr_), fr_])
        c, *_ = np.linalg.lstsq(A, ph_, rcond=None)
        taus[name] = (-c[1] / 360.0 * 1e3, c[0])

    ax1.axhline(-3, ls='--', lw=1, color='#c00', alpha=.6)
    ax1.axhline(0, lw=.8, color='#999')
    ax2.axhline(0, lw=.8, color='#999')
    ax2.axhline(-45, ls=':', lw=.9, color='#c00', alpha=.5)
    ax2.axhline(-90, ls=':', lw=.9, color='#c00', alpha=.5)
    ax1.set_ylabel('幅值 [dB]'); ax2.set_ylabel('相位 [°]')
    ax1.set_ylim(-8, 5)
    ax2.set_ylim(-200, 20)
    ticks = [0.5, 1, 2, 5, 10, 20, 50, 100, 120]
    for ax in (ax1, ax2):
        ax.grid(alpha=.3, which='major')
        ax.grid(alpha=.15, which='minor')
        ax.set_xscale('log')
        ax.xaxis.set_major_locator(FixedLocator(ticks))
        ax.xaxis.set_minor_formatter(NullFormatter())
        ax.set_xlim(0.45, 160)
    ax1.legend(loc='lower left', fontsize=8, ncol=4)
    if taus:
        txt = '低频相位斜率 ⇢ 等效延迟：\n' + '\n'.join(
            f'  {n}: {t:.2f} ms' for n, (t, _) in taus.items())
        ax2.text(0.52, 0.06, txt, transform=ax2.transAxes, fontsize=7.5,
                 va='bottom', ha='left',
                 bbox=dict(fc='white', ec='#bbb', alpha=.85, boxstyle='round,pad=0.35'))
    ax2.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f'{v:g}'))
    ax2.set_xlabel('频率 [Hz]')
    ax1.set_title(f'从轴速度 / 主轴速度 频率响应（单频拟合，驻留 {args.dwell:g}s，空心=R²<0.95）')
    png = os.path.join(args.out, 'bode.png')
    fig.savefig(png, dpi=130, bbox_inches='tight')
    print('\nsaved', png)

    # ---------------- 逐频点 CSV
    csv_out = os.path.join(args.out, 'frf.csv')
    with open(csv_out, 'w', encoding='utf-8-sig') as fh:
        head = ['f_Hz', 'A_master_mm_s', 'R2_master']
        for _, n in AXES:
            head += [f'{n}_gain', f'{n}_dB', f'{n}_phase_deg', f'{n}_R2']
        fh.write(','.join(head) + '\n')
        for r in rows:
            line = [f'{r["f"]:.3f}', f'{r["A_master"]:.2f}', f'{r["r2_master"]:.4f}']
            for _, n in AXES:
                if n in r:
                    g, p, r2 = r[n]
                    line += [f'{g:.4f}', f'{20*np.log10(g):.2f}', f'{p:.2f}', f'{r2:.4f}']
                else:
                    line += ['', '', '', '']
            fh.write(','.join(line) + '\n')
    print('saved', csv_out)

    # ---------------- 时域窗口
    if args.window:
        a, b = args.window
        mm = (tm >= a) & (tm <= b)
        fig2, (bx1, bx2) = plt.subplots(2, 1, figsize=(11, 6.6), sharex=True,
                                        gridspec_kw=dict(hspace=0.12))
        bx1.plot(tm[mm] * 1e3, vm[mm], '--', color='#333', lw=1.3, label='主轴')
        for k, (col, name) in enumerate(AXES):
            if name not in slaves:
                continue
            bx1.plot(tm[mm] * 1e3, slaves[name][mm], lw=1.0, color=COLORS[k], label=name)
            bx2.plot(tm[mm] * 1e3, slaves[name][mm] - vm[mm], lw=1.0, color=COLORS[k], label=name)
        bx1.set_ylabel('速度 [mm/s]'); bx2.set_ylabel('从轴 − 主轴 [mm/s]')
        bx1.legend(fontsize=8, ncol=5); bx1.grid(alpha=.3); bx2.grid(alpha=.3)
        bx2.set_xlabel(f'窗口内时间 [ms]（{a:.3f}~{b:.3f}s）')
        ttl = f'{args.window_f:.0f} Hz ' if args.window_f else ''
        bx1.set_title(f'{ttl}从轴对主轴的速度跟随')
        png2 = os.path.join(args.out, 'timewindow.png')
        fig2.savefig(png2, dpi=130, bbox_inches='tight')
        print('saved', png2)


if __name__ == '__main__':
    main()
