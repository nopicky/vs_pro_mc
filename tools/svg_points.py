# -*- coding: utf-8 -*-
"""把 frf.csv 转成 SVG 坐标点（给内联图用）"""
import csv, math

X0, X1 = 70, 640          # 绘图区
F0, F1 = 0.45, 160.0
YM0, YM1 = 62, 196        # 幅值区 dB +4 .. -6
YD0, YD1 = 248, 372       # 相位区 +20 .. -90

def xf(f):
    return X0 + (math.log10(f) - math.log10(F0)) / (math.log10(F1) - math.log10(F0)) * (X1 - X0)

def ym(db):
    return YM0 + (4 - db) / 10 * (YM1 - YM0)

def yd(ph):
    return YD0 + (20 - ph) / 110 * (YD1 - YD0)

rows = list(csv.DictReader(open(r'D:\work\w2026\vs_pro_mc\tools\out\frf.csv', encoding='utf-8-sig')))
for ax in ('Servo6', 'Servo8'):
    pts_m, pts_d = [], []
    for r in rows:
        f = float(r['f_Hz'])
        db = r[f'{ax}_dB']
        ph = r[f'{ax}_phase_deg']
        if not db:
            continue
        pts_m.append(f'{xf(f):.1f},{ym(float(db)):.1f}')
        pts_d.append(f'{xf(f):.1f},{yd(float(ph)):.1f}')
    print(ax, 'MAG')
    print(' '.join(pts_m))
    print(ax, 'PHASE')
    print(' '.join(pts_d))
    print()

print('TICKS')
for f in (0.5, 1, 2, 5, 10, 20, 50, 100):
    print(f, round(xf(f), 1))
print('BAND edges', round(xf(20), 1), round(xf(70), 1), round(xf(100), 1))
