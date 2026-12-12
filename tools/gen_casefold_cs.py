#!/usr/bin/env python3
# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""从 Unicode CaseFolding.txt 生成 C++ 简单大小写折叠表（状态 C + S）。

用法:
    python gen_casefold_cs.py <CaseFolding.txt> <output.inc>

不含 F（全量）与 T（土耳其语）。仅使用 Python 3 标准库。
"""

import argparse
import hashlib
import sys

EXPECTED_SHA256 = "4e55acfdc32825a22e87670e9056a3bf94ad7c5400065778e9e10f8314372bcf"


def sha256_of(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 16), b""):
            h.update(chunk)
    return h.hexdigest()


def parse(path):
    entries = {}  # 源码点 -> 映射标量
    with open(path, "r", encoding="utf-8", newline="") as f:
        for lineno, raw in enumerate(f, 1):
            line = raw.split("#", 1)[0].strip()
            if not line:
                continue
            fields = [x.strip() for x in line.split(";")]
            if len(fields) < 4:
                raise SystemExit(f"{path}:{lineno}: 字段数不足: {raw.rstrip()}")
            code_s, status, mapping = fields[0], fields[1], fields[2]
            if status not in ("C", "S"):
                continue
            src = int(code_s, 16)
            parts = mapping.split()
            assert len(parts) == 1, f"{path}:{lineno}: 映射不是单个标量: {mapping}"
            dst = int(parts[0], 16)
            assert src not in entries, f"{path}:{lineno}: 源码点重复: U+{src:04X}"
            entries[src] = dst
    return entries


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("input", help="CaseFolding.txt 路径")
    ap.add_argument("output", help="输出 .inc 路径")
    args = ap.parse_args()

    digest = sha256_of(args.input)
    if digest != EXPECTED_SHA256:
        print(f"错误: 输入 SHA-256 不符\n  期望: {EXPECTED_SHA256}\n  实际: {digest}", file=sys.stderr)
        return 1

    entries = parse(args.input)
    n = len(entries)

    lines = [
        "// 由 tools/gen_casefold_cs.py 从 Unicode 15.1.0 CaseFolding.txt（状态 C + S）生成，勿手改。",
        f"// 输入 SHA-256: {digest}；条目数: {n}",
        "static const uint32_t kCaseFoldCS[][2] = {",
    ]
    for src in sorted(entries):
        lines.append(f"    {{0x{src:08X}u, 0x{entries[src]:08X}u}},")
    lines.append("};")
    lines.append(f"static const uint32_t kCaseFoldCSCount = {n}u;")
    text = "\n".join(lines) + "\n"

    with open(args.output, "wb") as f:
        f.write(text.encode("utf-8"))

    print(f"写入 {args.output}: {n} 条目")
    return 0


if __name__ == "__main__":
    sys.exit(main())
