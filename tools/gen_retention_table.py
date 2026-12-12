#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""行为档案 2 的保留率表生成器。

T[k][j] 为实数 (k/256)^(j/16) 按最近偶数舍入到 binary32 的值，k = 1..256 外层、j = 1..16 内层，共 4096 项。
以 60 位十进制精度求 exp((j/16)·ln(k/256))，再按 binary32 最近偶数舍入（该精度下不会落在舍入中点附近）。
表的 16384 字节（每项 uint32 小端）SHA-256 必须等于规格给出的值，否则不写文件。

用法：python tools/gen_retention_table.py [输出路径，缺省 src/core/myr_retention_table.cpp]
"""
import hashlib
import struct
import sys
from decimal import Decimal, ROUND_HALF_EVEN, getcontext

SPEC_SHA256 = "B8038AE240C808A0EB87924E99E1352F3DC2D44DC7F623D488BD3671B28E23B2"

getcontext().prec = 60


def to_f32_bits(x: Decimal) -> int:
    """正有限 Decimal → binary32 位模式（最近偶数）。只处理本表的取值范围 (2^-8, 1]。"""
    assert x > 0
    e = 0
    two = Decimal(2)
    while x >= two ** (e + 1):
        e += 1
    while x < two ** e:
        e -= 1
    # x ∈ [2^e, 2^(e+1))；尾数 24 位
    scaled = x * (two ** (23 - e))
    n = int(scaled.to_integral_value(rounding=ROUND_HALF_EVEN))
    if n == 1 << 24:  # 进位到下一个二次幂
        n = 1 << 23
        e += 1
    assert (1 << 23) <= n < (1 << 24)
    assert -126 <= e <= 127
    return ((e + 127) << 23) | (n - (1 << 23))


def table() -> list:
    out = []
    for k in range(1, 257):
        lnr = (Decimal(k) / Decimal(256)).ln()
        for j in range(1, 17):
            if k == 256:
                out.append(0x3F800000)
            elif j == 16:
                out.append(to_f32_bits(Decimal(k) / Decimal(256)))
            else:
                out.append(to_f32_bits((Decimal(j) / Decimal(16) * lnr).exp()))
    return out


def main() -> int:
    path = sys.argv[1] if len(sys.argv) > 1 else "src/core/myr_retention_table.cpp"
    t = table()
    raw = b"".join(struct.pack("<I", v) for v in t)
    digest = hashlib.sha256(raw).hexdigest().upper()
    if digest != SPEC_SHA256:
        print("SHA-256 mismatch:", digest, file=sys.stderr)
        return 1
    lines = [
        "// 由 tools/gen_retention_table.py 生成，勿手改。行为档案 2 保留率表（W7D P2-04）。",
        "// T[k][j] = (k/256)^(j/16) 按最近偶数舍入到 binary32；k = 1..256 外层、j = 1..16 内层。",
        "// 16384 字节 SHA-256 = " + SPEC_SHA256,
        '#include "core/myr_retention_table.h"',
        "",
        "namespace miyura {",
        "",
        "const uint32_t kRetentionBits[4096] = {",
    ]
    for k in range(256):
        row = t[16 * k:16 * k + 16]
        lines.append("    " + ", ".join("0x%08xu" % v for v in row) + ",  // k = %d" % (k + 1))
    lines += ["};", "", "}  // namespace miyura", ""]
    with open(path, "w", encoding="utf-8", newline="\n") as f:
        f.write("\n".join(lines))
    print("ok", digest)
    return 0


if __name__ == "__main__":
    sys.exit(main())
