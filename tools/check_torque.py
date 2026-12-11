# -*- coding: utf-8 -*-
"""转矩谱：区分「机械谐振」与「陷波器」
- 反谐振(antiresonance)：负载不动(速度缺口) 但电机几乎不受力 -> 转矩小
- 谐振(resonance)：两质量反相扭转 -> 转矩大
- 陷波器(notch filter)：属于控制环内的滤波，转矩会跟着被压，但波形仍干净(R2高)
"""
import os
import sys
import numpy as np

sys.path.insert(0, r'D:\work\w2026\vs_pro_mc\tools')
import scope_bode as sb

FREQS = [0.5, 1, 2, 4, 6, 8, 10, 12, 14, 16, 18, 20, 24, 28, 32, 36, 40, 44, 48, 52, 56, 60,
         66, 72, 78, 84, 90, 96, 102, 108, 114, 120]

FILES = [
    (r'D:\softDownLoad\wechatqiye\Documents\WXWork\1688855852385845\Cache\File\2026-12\1ms扫频速度260振幅%6.csv',
     'NEW 1ms'),
    (r'D:\softDownLoad\wechatqiye\Documents\WXWork\1688855852385845\Cache\File\2026-12\扫频-2s.csv',
     'OLD'),
]


def fit(t, y, f):
    w = 2 * np.pi * f
    M = np.column_stack([np.ones_like(t), np.cos(w * t), np.sin(w * t)])
    c, *_ = np.linalg.lstsq(M, y, rcond=None)
    yh = M @ c
    r2 = 1 - np.sum((y - yh) ** 2) / (np.sum((y - y.mean()) ** 2) + 1e-30)
    return float(np.hypot(c[1], c[2])), float(r2)


TOR = [('Torque_actual_value_5', '轴0'), ('Torque_actual_value_6', '轴1'),
       ('Torque_actual_value_7', '轴2'), ('Torque_actual_value_8', '轴3')]
VEL = {'轴0': 'Velocity_actual_value_5', '轴1': 'Velocity_actual_value_6',
       '轴2': 'Velocity_actual_value_7', '轴3': 'Velocity_actual_value_8'}

for path, tag in FILES:
    chans = [c for c, _ in TOR] + list(VEL.values()) + ['FeedMasterVelMmS']
    df = sb.load_scope(path, chans, cache_dir=os.path.join(r'D:\work\w2026\vs_pro_mc\tools', 'cache'))
    t = df.index.values
    print(f'\n########## {tag} ##########')
    print(f'{"f":>6} | ' + ' | '.join(f'{n:^30}' for _, n in TOR))
    print(f'{"Hz":>6} | ' + ' | '.join(f'{"vel":>7}{"torque":>9}{"单位转矩":>11}' for _ in TOR))
    base = {}
    for j, f in enumerate(FREQS):
        seg = j + 1
        t0 = seg * 2.0
        if t0 + 2.0 > t[-1]:
            continue
        m = (t >= t0 + 0.12) & (t <= t0 + 1.88)
        tt = t[m]
        cells = []
        for c, name in TOR:
            vch = VEL[name]
            v = df[vch].values.astype(float)[m]
            to = df[c].values.astype(float)[m]
            if not np.isfinite(v).all() or not np.isfinite(to).all():
                cells.append(f'{"—":^30}'); continue
            s = np.median(df['FeedMasterVelMmS'].values[m]) / np.median(v)
            Av, _ = fit(tt, v * s, f)
            At, r2t = fit(tt, to, f)
            if f <= 2:
                base[name] = max(base.get(name, 1e-9), At)
            b = base.get(name, 1.0)
            cells.append(f'{Av:7.1f}{20*np.log10(At/b+1e-12):9.1f}{At/max(Av,1e-9):11.4f}')
        print(f'{f:6.1f} | ' + ' | '.join(cells))
    print('  （vel=从轴速度幅值 mm/s；torque=转矩基波相对 0.5~2Hz 的 dB；'
          '单位转矩=转矩/速度，反映"每单位速度要多少力"）')
