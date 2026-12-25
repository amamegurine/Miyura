# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""独立推导 miyura_rig 的逐位测试向量（不读取 C++ 实现，只依据风场与曲线的求值定义）。

rig 层的风场实现及对应的两个测试在 v0.1.2 中已移除，本脚本作为推导记录保留。

方法：用 Python 任意精度整数做 SplitMix64；用“双精度运算后立即舍入到 binary32”模拟单精度的
+ - * /（双精度有 53 位，大于 2*24+2，所以这样得到的结果与逐步单精度舍入逐位相同，这是 Figueroa
定理的标准结论）。输出为 C++ 数组字面量，供 tests/test_rig_wind.cpp、tests/test_rig_curve.cpp 使用；
C++ 实现的计算结果必须与这里逐位一致。

用法： python rig/tools/derive_vectors.py
"""
import struct

M64 = (1 << 64) - 1
G = 0x9E3779B97F4A7C15


def f32(x):
    return struct.unpack('<f', struct.pack('<f', x))[0]


def bits(x):
    return struct.unpack('<I', struct.pack('<f', x))[0]


def mix(z):
    z = ((z ^ (z >> 30)) * 0xBF58476D1CE4E5B9) & M64
    z = ((z ^ (z >> 27)) * 0x94D049BB133111EB) & M64
    return z ^ (z >> 31)


def counter_hash(seed, a, b):
    h = mix((seed + G * (a + 1)) & M64)
    return mix((h + G * ((b & M64) + 1)) & M64)


def lattice(seed, axis, cell):
    k = counter_hash(seed, axis, cell) >> 40  # 24 位
    return f32(f32(k * 2.0 ** -23) - 1.0)


def floor_f(x):
    import math
    return math.floor(x)


def noise1d(seed, axis, x):
    c = floor_f(x)
    t = f32(x - c)
    a = f32(2.0 * t)
    b = f32(3.0 - a)
    q = f32(t * t)
    s = f32(q * b)
    s = min(max(s, 0.0), 1.0)
    v0 = lattice(seed, axis, c)
    v1 = lattice(seed, axis, c + 1)
    d = f32(v1 - v0)
    m = f32(d * s)
    return f32(v0 + m)


def wind_sample(seed, freq, amp, sync, chain, frame, base):
    pos = f32(f32(frame) * freq)
    u = f32((counter_hash(seed, 0x100, chain) >> 40) * 2.0 ** -24)
    span = f32(u * 1024.0)
    off = f32(f32(1.0 - sync) * span)
    x = f32(pos + off)
    out = []
    for axis in range(3):
        n = noise1d(seed, axis, x)
        t = f32(amp * n)
        out.append(f32(base[axis] + t))
    return out


def curve_eval(keys, t):
    if t <= keys[0][0]:
        return keys[0][1]
    if t >= keys[-1][0]:
        return keys[-1][1]
    k = 0
    while not (t < keys[k + 1][0]):
        k += 1
    (t0, v0), (t1, v1) = keys[k], keys[k + 1]
    du = f32(t1 - t0)
    u = f32(f32(t - t0) / du)
    u = min(max(u, 0.0), 1.0)
    w0 = f32(1.0 - u)
    r = f32(f32(v0 * w0) + f32(v1 * u))
    return min(max(r, min(v0, v1)), max(v0, v1))


def hexs(vals):
    return ", ".join("0x%08xu" % bits(v) for v in vals)


def main():
    print("// splitmix64 mix(GAMMA) =", hex(mix(G)), "(公开的 SplitMix64 种子 0 首个输出 0xE220A8397B1DCDAF)")
    assert mix(G) == 0xE220A8397B1DCDAF
    print("// counter_hash(1,2,3) =", hex(counter_hash(1, 2, 3)))

    seed = 12345
    print("// lattice seed=12345 axis=0 cells -2..3")
    cells = [-2, -1, 0, 1, 2, 3]
    print("{%s}" % hexs([lattice(seed, 0, c) for c in cells]))
    print("// lattice seed=12345 axis=1 cells 0..2")
    print("{%s}" % hexs([lattice(seed, 1, c) for c in range(3)]))

    xs = [0.0, 0.25, 0.5, 0.75, 1.0, 2.5, -0.5, 123.456, 1000.001]
    print("// noise1d seed=12345 axis=0 x =", xs)
    print("{%s}" % hexs([noise1d(seed, 0, f32(x)) for x in xs]))

    print("// wind seed=42 freq=0.1 amp=2 sync=0.5 base=(1,0,-1): (chain,frame) -> xyz")
    for chain, frame in [(0, 0), (0, 1), (1, 0), (2, 7), (5, 1000), (255, 123456)]:
        v = wind_sample(42, f32(0.1), 2.0, 0.5, chain, frame, [1.0, 0.0, -1.0])
        print("{%d, %d, {%s}}," % (chain, frame, hexs(v)))
    print("// wind sync=1 (all chains in phase) seed=7 freq=0.25 amp=1 base=0: chain 0 and 9 frame 5")
    for chain in (0, 9):
        print("{%s}" % hexs(wind_sample(7, 0.25, 1.0, 1.0, chain, 5, [0.0, 0.0, 0.0])))

    # 曲线：keys (0,0),(0.5,1),(1,0.5)；N=5 按序号；弧长 seg = 1,2,3,4
    keys = [(0.0, 0.0), (f32(0.5), 1.0), (1.0, f32(0.5))]
    ts = [f32(i / 4.0) for i in range(5)]
    print("// curve A keys (0,0),(0.5,1),(1,0.5), N=5 by index")
    print("{%s}" % hexs([curve_eval(keys, t) for t in ts]))
    seg = [1.0, 2.0, 3.0, 4.0]
    tot = 0.0
    for L in seg:
        tot = f32(tot + L)
    s = 0.0
    tsa = [0.0]
    for L in seg:
        s = f32(s + L)
        tsa.append(min(f32(s / tot), 1.0))
    print("// curve A N=5 by arc length seg=1,2,3,4 ; t =", tsa)
    print("{%s}" % hexs([curve_eval(keys, t) for t in tsa]))
    # 曲线 B：非整齐关键点，N=7
    keysB = [(f32(0.1), f32(0.02)), (f32(0.7), f32(0.05)), (1.0, f32(0.01))]
    ts = [f32(i / 6.0) for i in range(7)]
    print("// curve B keys (0.1,0.02),(0.7,0.05),(1,0.01), N=7 by index")
    print("{%s}" % hexs([curve_eval(keysB, t) for t in ts]))
    # 曲线 C：N=1 与 N=2
    print("// curve A N=1 ->", hexs([curve_eval(keys, 0.0)]), " N=2 ->", hexs([curve_eval(keys, 0.0), curve_eval(keys, 1.0)]))


if __name__ == "__main__":
    main()
