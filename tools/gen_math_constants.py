# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""由数学定义生成数学函数实现所需的常数（仅依赖 mpmath 的任意精度算术）。

输出：
  - 2/pi 的前 448 个二进制小数位，按 64 位分组，高位在前；
  - pi、pi/2 的双双精度（hi, lo）分解；
  - 校验中给出的单精度位模式。
"""
import struct
import mpmath as mp

mp.mp.prec = 2000

def f32_bits(v):
    """把高精度实数按 IEEE 754 binary32 就近取偶舍入，返回位模式（仅正规数范围）。"""
    v = mp.mpf(v)
    sign = 0
    if v < 0:
        sign = 1
        v = -v
    e = int(mp.floor(mp.log(v, 2)))
    q = max(e, -126) - 23
    n = v / mp.mpf(2) ** q
    m = int(mp.floor(n))
    frac = n - m
    if frac > mp.mpf(0.5) or (frac == mp.mpf(0.5) and (m & 1)):
        m += 1
    val = float(m) * 2.0 ** q
    b = struct.unpack('<I', struct.pack('<f', val))[0]
    return b | (sign << 31)

def dd(v):
    hi = float(mp.mpf(v))
    lo = float(mp.mpf(v) - hi)
    return hi, lo

def hexd(x):
    return '0x%016x' % struct.unpack('<Q', struct.pack('<d', x))[0]

two_over_pi = mp.mpf(2) / mp.pi
T = int(mp.floor(two_over_pi * mp.mpf(2) ** 448))
limbs = [(T >> (64 * (6 - i))) & ((1 << 64) - 1) for i in range(7)]
print('// 2/pi bits 1..448 (MSB first)')
print(', '.join('0x%016xULL' % l for l in limbs))
for name, v in (('pi', mp.pi), ('pi/2', mp.pi / 2), ('pi/4', mp.pi / 4), ('ln2', mp.log(2)), ('1/ln2', 1 / mp.log(2))):
    hi, lo = dd(v)
    print(name, 'dd =', hexd(hi), hexd(lo))
# Verify exp_f32 overflow/underflow thresholds
ovf_max_finite = mp.log(mp.mpf(2) ** 128 - mp.mpf(2) ** 103)
unf_min_sub = mp.log(mp.mpf(2) ** -150)
print('exp_ovf_boundary =', hex(f32_bits(ovf_max_finite)), float(ovf_max_finite))
print('exp_unf_boundary =', hex(f32_bits(unf_min_sub)), float(unf_min_sub))
for name, v, want in (('pi', mp.pi, 0x40490fdb), ('pi/2', mp.pi / 2, 0x3fc90fdb),
                      ('pi/4', mp.pi / 4, 0x3f490fdb), ('3pi/4', 3 * mp.pi / 4, 0x4016cbe4),
                      ('pi/180', mp.pi / 180, 0x3c8efa35), ('180/pi', 180 / mp.pi, 0x42652ee1),
                      ('1e-6', mp.mpf('1e-6'), 0x358637bd), ('1e-4', mp.mpf('1e-4'), 0x38d1b717),
                      ('0.01', mp.mpf('0.01'), 0x3c23d70a), ('1e-30', mp.mpf('1e-30'), 0x0da24260),
                      ('0.2', mp.mpf('0.2'), 0x3e4ccccd), ('9.8', mp.mpf('9.8'), 0x411ccccd)):
    got = f32_bits(v)
    print('%-7s 0x%08x %s' % (name, got, 'OK' if got == want else 'MISMATCH want 0x%08x' % want))
