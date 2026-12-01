#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""分析 数据.md 中的 VSDEBUG 记录, 定位追不上/晃动根因"""
import re, statistics

data = open('视觉相关/数据.md', encoding='utf-8').read()
pat = re.compile(
    r'\[VS\] x=(\d+) y=(\d+) \| ePx=(-?\d+) ePy=(-?\d+) \| '
    r'Pan: dly=(\d+) frq=(\d+)Hz dir=(\d+) act=(\d+) \| '
    r'Tilt: dly=(\d+) frq=(\d+)Hz dir=(\d+) act=(\d+)')
rows = pat.findall(data)
print(f'解析到 {len(rows)} 条记录')

ePx = [int(r[2]) for r in rows]
pan_dly = [int(r[4]) for r in rows]
pan_dir = [int(r[6]) for r in rows]
pan_act = [int(r[7]) for r in rows]

# 过零检测
signs = [1 if e > 0 else (-1 if e < 0 else 0) for e in ePx]
zc = [i for i in range(1, len(signs))
      if signs[i-1] != 0 and signs[i] != 0 and signs[i-1] != signs[i]]

print('\n=== ePx 振荡分析 (5Hz 采样, 200ms/点) ===')
print(f'过零次数: {len(zc)} / {len(ePx)} 点')
if len(zc) > 2:
    intervals = [zc[i+1] - zc[i] for i in range(len(zc)-1)]
    avg_int = statistics.mean(intervals)
    print(f'过零间隔均值: {avg_int:.1f} 点 = {avg_int*0.2:.2f}s')
    print(f'等效振荡频率: {1.0/(2*avg_int*0.2):.2f} Hz')
    amps = [max(abs(e) for e in ePx[zc[i]:zc[i+1]])
            for i in range(len(zc)-1) if ePx[zc[i]:zc[i+1]]]
    print(f'过零幅度: 均值={statistics.mean(amps):.1f}px 最大={max(amps)}px')

print('\n=== 方向翻转统计 ===')
flips = sum(1 for i in range(1, len(pan_dir))
            if pan_dir[i] != pan_dir[i-1] and pan_act[i] and pan_act[i-1])
print(f'dir翻转(连续act=1): {flips} 次')

print('\n=== 误差统计 ===')
active = [abs(e) for i, e in enumerate(ePx) if pan_act[i]]
all_abs = [abs(e) for e in ePx]
print(f'全部|ePx|: 均值={statistics.mean(all_abs):.1f} 最大={max(all_abs)}')
if active:
    print(f'活跃时|ePx|: 均值={statistics.mean(active):.1f} 最大={max(active)}')
small = sum(1 for i in range(len(ePx)) if pan_act[i] and abs(ePx[i]) < 15)
ta = sum(pan_act)
print(f'|ePx|<15px 仍在转: {small}/{ta} = {100*small/max(ta,1):.0f}%')

print('\n=== 大误差速度(查极速饱和, 极限833Hz/1200us) ===')
big = [(int(r[2]), int(r[4]), int(r[5])) for r in rows
       if abs(int(r[2])) > 80 and int(r[7])]
for e, dly, frq in big[:10]:
    print(f'  ePx={e:4d} dly={dly:5d}us frq={frq}Hz')

# 查找 "追不上" 的典型模式: 大误差但速度不快
print('\n=== 追不上检测: 大误差+低速度(异常) ===')
slow_big = [(int(r[2]), int(r[4]), int(r[5]))
            for r in rows if abs(int(r[2])) > 40 and int(r[7]) and int(r[4]) > 3500]
for e, dly, frq in slow_big[:8]:
    print(f'  ePx={e:4d} 但 dly={dly}us 仅{frq}Hz')

# 过冲检测: 误差正负交替且幅度递减
print('\n=== 过零序列(看是否减幅振荡) ===')
seq = []
for idx in zc[:15]:
    seg_max = max(abs(e) for e in ePx[max(0, idx-3):idx+3])
    seq.append(seg_max)
print(f'前{len(seq)}个过零点附近幅度: {seq}')
