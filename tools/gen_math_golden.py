# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""生成正确舍入黄金向量（数学真值来自 mpmath 任意精度算术）。

用法：python tools/gen_math_golden.py [额外输入文件 ...]
输出：tests/data/math_golden.txt，每行 "<函数> <输入位模式...> <期望位模式>"（十六进制）。
额外输入文件的每行格式为 "sin <hex>"、"cos <hex>" 或 "atan2 <hexy> <hexx>"，
用于收录验证工具扫描出的“快速路径不安全”的困难输入。
"""
import os
import random
import struct
import sys

import mpmath as mp

mp.mp.prec = 360

def f_from_bits(b):
    return struct.unpack('<f', struct.pack('<I', b))[0]

def bits_from_f(f):
    return struct.unpack('<I', struct.pack('<f', f))[0]

def round_f32_bits(v, negzero=False):
    """把 mpf 实数按 binary32 就近取偶舍入，返回位模式。"""
    if v == 0:
        return 0x80000000 if negzero else 0
    sign = 0
    if v < 0:
        sign = 1
        v = -v
    e = int(mp.floor(mp.log(v, 2)))
    # log2 可能因舍入差一，校正到 2^e <= v < 2^(e+1)
    while mp.mpf(2) ** e > v:
        e -= 1
    while mp.mpf(2) ** (e + 1) <= v:
        e += 1
    q = max(e, -126) - 23
    n = v / mp.mpf(2) ** q
    m = int(mp.floor(n))
    frac = n - m
    if frac > mp.mpf(0.5) or (frac == mp.mpf(0.5) and (m & 1)):
        m += 1
    if m == 0:
        return sign << 31
    val = float(m) * 2.0 ** q
    return bits_from_f(val) | (sign << 31)

def golden_sin(b):
    x = mp.mpf(f_from_bits(b))
    return round_f32_bits(mp.sin(x), negzero=(b >> 31) == 1)

def golden_cos(b):
    x = mp.mpf(f_from_bits(b))
    return round_f32_bits(mp.cos(x))

def golden_sqrt(b):
    x = mp.mpf(f_from_bits(b))
    return round_f32_bits(mp.sqrt(x), negzero=(b >> 31) == 1)

def golden_atan2(by, bx):
    y = mp.mpf(f_from_bits(by))
    x = mp.mpf(f_from_bits(bx))
    return round_f32_bits(mp.atan2(y, x), negzero=(by >> 31) == 1)

def finite_random_bits(rng, allow_neg=True):
    while True:
        b = rng.getrandbits(32)
        if not allow_neg:
            b &= 0x7fffffff
        if (b & 0x7f800000) != 0x7f800000:
            return b

def main():
    rng = random.Random(20261121)
    out = []

    # ---- sqrt：10000 组 ----
    sq = [0x00000000, 0x80000000, 0x00000001, 0x00000002, 0x007fffff, 0x00800000,
          0x3f800000, 0x40000000, 0x40800000, 0x7f7fffff, 0x3f800001, 0x3f7fffff]
    while len(sq) < 10000:
        sq.append(finite_random_bits(rng, allow_neg=False))
    for b in sq:
        out.append('sqrt %08x %08x' % (b, golden_sqrt(b)))

    # ---- sin / cos ----
    tr = [0x00000001, 0x80000001, 0x00800000, 0x39800000, 0x3f000000, 0x3f490fda, 0x3f490fdb,
          0x3fc90fdb, 0x40490fdb, 0x40c90fdb, 0x7f7fffff, 0xff7fffff, 0x4b800000, 0x5d5e0b6b,
          0x501502f9, 0x7149f2ca, 0x3f800000, 0xbf800000]
    for k in range(-200, 201):
        c = bits_from_f(float(mp.mpf(k) * mp.pi / 2)) if k != 0 else 0x3f800000
        for d in range(-3, 4):
            bb = c + d
            if (bb & 0x7f800000) != 0x7f800000:
                tr.append(bb & 0xffffffff)
    hundred_pi = float(100 * mp.pi)
    for _ in range(3000):
        tr.append(bits_from_f(rng.uniform(-hundred_pi, hundred_pi)))
    for _ in range(8000):
        tr.append(finite_random_bits(rng))
    for _ in range(2000):  # 小指数段
        e = rng.randint(100, 140)
        tr.append((rng.getrandbits(1) << 31) | (e << 23) | rng.getrandbits(23))
    for b in tr:
        out.append('sin %08x %08x' % (b, golden_sin(b)))
        out.append('cos %08x %08x' % (b, golden_cos(b)))

    # ---- atan2：四象限、八个半轴附近、极小角、大指数比 ----
    at = []
    for _ in range(6000):
        at.append((finite_random_bits(rng), finite_random_bits(rng)))
    for _ in range(4000):
        ey = rng.randint(110, 145)
        ex = rng.randint(110, 145)
        at.append(((rng.getrandbits(1) << 31) | (ey << 23) | rng.getrandbits(23),
                   (rng.getrandbits(1) << 31) | (ex << 23) | rng.getrandbits(23)))
    for _ in range(2000):  # y ≈ x
        x = finite_random_bits(rng)
        d = rng.randint(-4, 4)
        y = (x & 0x7fffffff) + d
        if (y & 0x7f800000) == 0x7f800000 or y < 1:
            continue
        at.append((y | (rng.getrandbits(1) << 31), x))
    for _ in range(1000):  # 极小角 / 极大比
        at.append(((rng.getrandbits(1) << 31) | rng.randint(1, 0x00ffffff),
                   (rng.getrandbits(1) << 31) | (rng.randint(200, 254) << 23) | rng.getrandbits(23)))
    for (by, bx) in at:
        if (by & 0x7fffffff) == 0 or (bx & 0x7fffffff) == 0:
            continue
        out.append('atan2 %08x %08x %08x' % (by, bx, golden_atan2(by, bx)))

    # ---- 困难输入 ----
    for path in sys.argv[1:]:
        with open(path) as f:
            for line in f:
                p = line.split()
                if not p:
                    continue
                if p[0] in ('sin', 'cos'):
                    b = int(p[1], 16)
                    g = golden_sin(b) if p[0] == 'sin' else golden_cos(b)
                    out.append('%s %08x %08x' % (p[0], b, g))
                elif p[0] == 'atan2':
                    by, bx = int(p[1], 16), int(p[2], 16)
                    out.append('atan2 %08x %08x %08x' % (by, bx, golden_atan2(by, bx)))

    here = os.path.dirname(os.path.abspath(__file__))
    dst = os.path.join(here, '..', 'tests', 'data', 'math_golden.txt')
    os.makedirs(os.path.dirname(dst), exist_ok=True)
    with open(dst, 'w', newline='\n') as f:
        f.write('\n'.join(out) + '\n')
    print('wrote', len(out), 'vectors to', os.path.normpath(dst))

if __name__ == '__main__':
    main()
