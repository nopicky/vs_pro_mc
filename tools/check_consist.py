# -*- coding: utf-8 -*-
"""决定性诊断：速度相位滞后 vs 位置跟随误差 是否自洽
若速度真滞后 tau，位置误差幅值应为 A*tau；实测跟随误差若远小，
说明速度相位差是信号层面的伪像（滤波/时间戳错位）。
"""
import os
import sys
import numpy as np

sys.path.insert(0, r'D:\work\w2026\vs_pro_mc\tools')
import scope_bode as sb

NEW = r'D:\softDownLoad\wechatqiye\Documents\WXWork\1688855852385845\Cache\File\2026-12\1ms扫频速度260振幅%6.csv'
FREQS = [0.5, 1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60,
         66, 72, 78, 84, 90, 96, 102, 108, 114, 120]


def fit(t, y, f):
    w = 2 * np.pi * f
    M = np.column_stack([np.ones_like(t), np.cos(w * t), np.sin(w * t)])
    c, *_ = np.linalg.lstsq(M, y, rcond=None)
    yh = M @ c
    r2 = 1 - np.sum((y - yh) ** 2) / (np.sum((y - y.mean()) ** 2) + 1e-30)
    return float(np.hypot(c[1], c[2])), float(np.arctan2(c[2], c[1])), float(r2)


def main():
    chans = ['FeedMasterVelMmS', 'FeedMasterPhase',
             'Velocity_actual_value_5', 'Velocity_actual_value_6',
             'Velocity_actual_value_7', 'Velocity_actual_value_8',
             'Axis0FollowErrMm', 'Axis1FollowErrMm', 'Axis2FollowErrMm', 'Axis3FollowErrMm',
             'Axis0IdealErrMm', 'Axis1IdealErrMm', 'Axis2IdealErrMm', 'Axis3IdealErrMm',
             'Velocity_offset', 'Torque_offset', 'Target_velocity_6']
    df = sb.load_scope(NEW, chans, cache_dir=os.path.join(r'D:\work\w2026\vs_pro_mc\tools', 'cache'))
    t = df.index.values
    vm = df['FeedMasterVelMmS'].values.astype(float)
    print('=== 通道量级体检 ===')
    for c in chans:
        v = df[c].values.astype(float)
        ok = np.isfinite(v)
        print(f'  {c:<26} mean={np.nanmean(v):12.3f} min={np.nanmin(v):12.3f} '
              f'max={np.nanmax(v):12.3f} nan={1-ok.mean():.1%}')

    vel_names = ['Velocity_actual_value_5', 'Velocity_actual_value_6',
                 'Velocity_actual_value_7', 'Velocity_actual_value_8']

    print('\n=== 速度相位 vs 位置跟随误差 自洽性 ===')
    hdr = f'{"f[Hz]":>7} {"Am":>6} {"slave_amp":>10} {"ph":>7} {"tau_ms":>7} ' \
          f'{"理论位置误差":>12} {"实测跟随误差":>12}'
    print(hdr)
    for j, f in enumerate(FREQS):
        seg = j + 1
        t0, t1 = seg * 2.0, seg * 2.0 + 2.0
        if t1 > t[-1]:
            continue
        m = (t >= t0 + 0.12) & (t <= t1 - 0.12)
        tt, mst = t[m], vm[m]
        Am, pm, _ = fit(tt, mst, f)
        if Am < 30:
            continue
        # 用 Servo5（轴0）做代表，同时也算 Axis0
        y = df['Velocity_actual_value_5'].values.astype(float)[m]
        s = np.median(vm[m]) / np.median(y)
        As, ps, r2s = fit(tt, y * s, f)
        dph = np.degrees(np.angle(np.exp(1j * (pm - ps))))
        tau = -dph / 360.0 / f * 1e3
        pred_pos = As * abs(tau) * 1e-3 if f < 45 else np.nan   # mm
        fe = df['Axis0FollowErrMm'].values.astype(float)[m]
        ok = np.isfinite(fe)
        A_fe = fit(tt[ok], fe[ok], f)[0] if ok.sum() > 100 else np.nan
        print(f'{f:7.1f} {Am:6.0f} {As:10.2f} {dph:7.1f} {tau:7.2f} '
              f'{pred_pos:12.3f} {A_fe:12.3f}   Am/A_fe={As/A_fe if A_fe>1e-9 else np.inf:7.1f}')

    print('\n=== 主轴速度 vs d(Phase)/dt ===')
    ph = df['FeedMasterPhase'].values.astype(float)
    dph = np.gradient(ph, t)      # phase per s
    print(f'  FeedMasterPhase 范围 {np.nanmin(ph):.1f} ~ {np.nanmax(ph):.1f}, 单调={np.all(np.diff(ph)>=-1e-9)}')
    for j, f in enumerate([1, 4, 20, 60]):
        seg = FREQS.index(f) + 1
        t0, t1 = seg * 2.0, seg * 2.0 + 2.0
        m = (t >= t0 + 0.12) & (t <= t1 - 0.12)
        tt = t[m]
        a1, p1, _ = fit(tt, vm[m], f)
        a2, p2, _ = fit(tt, dph[m], f)
        d = np.degrees(np.angle(np.exp(1j * (p1 - p2))))
        print(f'  f={f:5.1f}  masterVel amp={a1:8.2f} ph={np.degrees(p1):7.1f} | '
              f'dPhase/dt amp={a2:10.3f} ph={np.degrees(p2):7.1f} | 相位差={d:7.1f}° '
              f'(={-d/360/f*1e3:6.2f}ms)')


if __name__ == '__main__':
    main()
