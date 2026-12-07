# -*- coding: utf-8 -*-
"""TwinCAT Scope CSV 解析 + 扫频 FRF/Bode 工具（无第三方外部依赖，pandas/numpy/matplotlib 即可）

用法:
    python bode_scan.py <csv> [--out 目录]

输出:
    bode.png          幅频/相频（复刻同事版式）
    timewindow.png    指定频点的时域窗口对比
    frf.csv           逐频点原始结果
"""
import io
import os
import re
import sys
import argparse
import hashlib

import numpy as np
import pandas as pd


# ---------------------------------------------------------------- Scope 解析

def parse_scope_header(path, max_scan=200):
    """解析 TwinCAT Scope CSV 头，返回 (channel_names, data_start_line, sample_ms)"""
    meta = []
    with io.open(path, 'r', encoding='utf-8', errors='replace') as f:
        for _ in range(max_scan):
            line = f.readline()
            if line == '':
                break
            meta.append(line.rstrip('\r\n'))

    # 找 Name 行：格式是 "Name\t值\tName\t值..."（交替），按 'Name' 前缀切
    names = None
    start = None
    for i, line in enumerate(meta):
        if line.startswith('Name\t'):
            parts = re.split(r'(?=Name\t)', line)
            names = [p[5:].strip() for p in parts if p.startswith('Name\t')]
        if names is not None and re.match(r'^\d{9,}', line):
            start = i
            break
    if names is None or start is None:
        raise RuntimeError('不是标准 TwinCAT Scope CSV：找不到 Name 行或数据行')

    # 每通道采样周期 [ms]
    sample_ms = None
    for line in meta[:start]:
        if line.startswith('SampleTime'):
            parts = re.split(r'(?=SampleTime)', line)
            sample_ms = [float(p.replace('SampleTime[ms]', '').strip())
                         for p in parts if p.startswith('SampleTime')]
            break

    return names, start, sample_ms


def load_scope(path, channels=None, cache_dir=None):
    """读取 Scope CSV -> DataFrame(index=秒, columns=通道名)

    channels: 需要的通道名列表（None=全部）。解析一次后缓存 .npz 加速二次加载。
    注意：TwinCAT Scope 导出会裁掉行尾空单元格，各行列数不等，不能用 read_csv。
    """
    names, start, sample_ms = parse_scope_header(path)
    want = channels or names
    cache_dir = cache_dir or '.'
    os.makedirs(cache_dir, exist_ok=True)
    tag = hashlib.md5('|'.join(want).encode('utf-8')).hexdigest()[:10]
    base = os.path.splitext(os.path.basename(path))[0]
    cache = os.path.join(cache_dir, f'{base}_{tag}.npz')
    if os.path.exists(cache) and os.path.getmtime(cache) >= os.path.getmtime(path):
        z = np.load(cache, allow_pickle=True)
        return pd.DataFrame(z['v'], index=z['t'], columns=list(z['c']))

    vcols = [2 * names.index(c) + 1 for c in want]
    need = [0] + vcols
    t, cols = [], [[] for _ in need]
    with io.open(path, 'r', encoding='utf-8', errors='replace') as f:
        for i, line in enumerate(f):
            if i <= start:
                continue
            parts = line.rstrip('\r\n').split('\t')
            if len(parts) < 2:
                continue
            t.append(float(parts[0]))
            for j, c in enumerate(need):
                v = parts[c] if c < len(parts) else ''
                cols[j].append(float(v) if v else np.nan)

    t = (np.asarray(t, dtype=np.float64) - float(t[0])) * 1e-7      # 100ns -> s
    out = pd.DataFrame(np.column_stack([np.asarray(c) for c in cols[1:]]),
                       columns=want, index=t)
    np.savez_compressed(cache, t=out.index.values, v=out.values,
                        c=np.array(want, dtype=object))
    return out


# ---------------------------------------------------------------- 扫频 FRF

def sine_fit(t, y, f):
    """对已知频率 f 做最小二乘基波拟合，返回 (幅值, 相位rad, R²)

    模型 y = c0 + a·cos(2πft) + b·sin(2πft)  →  A·cos(2πft − φ)，φ=atan2(b,a)
    """
    w = 2 * np.pi * f
    M = np.column_stack([np.ones_like(t), np.cos(w * t), np.sin(w * t)])
    coef, *_ = np.linalg.lstsq(M, y, rcond=None)
    yhat = M @ coef
    ss_res = np.sum((y - yhat) ** 2)
    ss_tot = np.sum((y - y.mean()) ** 2) + 1e-30
    r2 = 1.0 - ss_res / ss_tot
    a, b = coef[1], coef[2]
    return float(np.hypot(a, b)), float(np.arctan2(b, a)), float(r2)


def segment_frf(t, x, y, f, t_span=None):
    """一段数据上算 H = Y/X（复），返回 gain/phase_deg/r2x/r2y"""
    Ax, px, r2x = sine_fit(t, x, f)
    Ay, py, r2y = sine_fit(t, y, f)
    if Ax < 1e-9:
        return np.nan, np.nan, r2x, r2y
    gain = Ay / Ax
    phase = np.degrees(np.angle(np.exp(1j * (py - px))))
    return gain, phase, r2x, r2y


def auto_segments(t, x, dwell_s):
    """按固定驻留时间切段；首段从 0 开始"""
    t0, t1 = t[0], t[-1]
    edges = np.arange(t0, t1, dwell_s)
    return [(edges[i], min(edges[i + 1], t1)) for i in range(len(edges) - 1)]


def dominant_freq(t, y):
    """用 FFT 峰值估计该段主导频率（去均值 + Hann 窗）"""
    dt = np.median(np.diff(t))
    y = y - y.mean()
    w = np.hanning(len(y))
    Y = np.abs(np.fft.rfft(y * w))
    fr = np.fft.rfftfreq(len(y), dt)
    k = np.argmax(Y[1:]) + 1
    return float(fr[k])
