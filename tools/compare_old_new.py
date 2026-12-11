# -*- coding: utf-8 -*-
"""新旧两次扫频数据对比（同 260 m/min / ±260 mm/s / 33 频点）
用于判断两次实验的配置是否发生了变化。
"""
import csv
import os

import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import FixedLocator, NullFormatter, FuncFormatter

plt.rcParams['font.sans-serif'] = ['Microsoft YaHei', 'SimHei', 'DejaVu Sans']
plt.rcParams['axes.unicode_minus'] = False

HERE = os.path.dirname(os.path.abspath(__file__))


def load(path, axis):
    f, db, ph, r2 = [], [], [], []
    with open(path, encoding='utf-8-sig') as fh:
        for row in csv.DictReader(fh):
            v = row.get(f'{axis}_dB', '')
            if v == '':
                continue
            f.append(float(row['f_Hz']))
            db.append(float(v))
            ph.append(float(row[f'{axis}_phase_deg']))
            r2.append(float(row[f'{axis}_R2']))
    return map(np.array, (f, db, ph, r2))


def main():
    fig, (a1, a2) = plt.subplots(2, 1, figsize=(10.2, 6.8), sharex=True,
                                 gridspec_kw=dict(hspace=0.09))
    cfgs = [('out_old/frf.csv', '旧文件 扫频-2s（混合采样）', '#999999', '--'),
            ('out_1ms260/frf.csv', '本次 1ms 扫频（全 1ms）', '#d62728', '-')]
    for axis in ('Servo6',):
        for p, lbl, c, ls in cfgs:
            f, db, ph, r2 = load(os.path.join(HERE, p), axis)
            good = r2 >= 0.95
            a1.plot(f, db, ls, color=c, lw=1.3, label=lbl)
            a1.plot(f[good], db[good], 'o', color=c, ms=3)
            a2.plot(f, ph, ls, color=c, lw=1.3, label=lbl)
            a2.plot(f[good], ph[good], 'o', color=c, ms=3)
            lo = f <= 20
            if lo.sum() >= 3:
                A = np.column_stack([np.ones(lo.sum()), f[lo]])
                cc, *_ = np.linalg.lstsq(A, ph[lo], rcond=None)
                tau = -cc[1] / 360 * 1e3
                a2.annotate(f'{tau:.2f} ms', (12, np.interp(12, f, ph)), fontsize=8,
                            color=c, xytext=(6, -12 if '旧' in lbl else 6),
                            textcoords='offset points')

    for ax in (a1, a2):
        ax.grid(alpha=.3)
        ax.set_xscale('log')
        ax.xaxis.set_major_locator(FixedLocator([0.5, 1, 2, 5, 10, 20, 50, 100, 120]))
        ax.xaxis.set_minor_formatter(NullFormatter())
        ax.set_xlim(0.45, 160)
    a1.axhline(-3, ls='--', lw=1, color='#c00', alpha=.55)
    a1.axhline(0, lw=.8, color='#999')
    a2.axhline(0, lw=.8, color='#999')
    a1.set_ylim(-8, 5); a2.set_ylim(-200, 20)
    a1.set_ylabel('幅值 [dB]'); a2.set_ylabel('相位 [°]')
    a1.legend(fontsize=8, loc='lower left')
    a1.set_title('Servo6（轴1）两次扫频对比：同 260 m/min / ±260 mm/s / 33 频点')
    a2.xaxis.set_major_formatter(FuncFormatter(lambda v, _: f'{v:g}'))
    a2.set_xlabel('频率 [Hz]')
    png = os.path.join(HERE, 'out_1ms260', 'compare_old_new.png')
    fig.savefig(png, dpi=130, bbox_inches='tight')
    print('saved', png)


if __name__ == '__main__':
    main()
