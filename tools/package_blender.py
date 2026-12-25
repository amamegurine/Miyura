# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""Assemble the Blender extension zip (and optional tester distribution bundle).

Usage:
  python tools/package_blender.py [--dll PATH] [--out DIR] [--blender EXE] [--bundle]
"""
import argparse
import ctypes
import datetime
import hashlib
import json
import os
import re
import shutil
import subprocess
import sys
import zipfile

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
PKG = os.path.join(ROOT, "hosts", "blender", "miyura_blender")
PRESETS = os.path.join(ROOT, "rig", "presets")


def default_dll():
    cands = [
        os.path.join(ROOT, "build", "msvc", "Release", "miyura.dll"),
        os.path.join(ROOT, "build", "clang", "miyura.dll"),
    ]
    existing = [p for p in cands if os.path.isfile(p)]
    return max(existing, key=os.path.getmtime) if existing else cands[0]


def manifest_version():
    with open(os.path.join(PKG, "blender_manifest.toml"), encoding="utf-8") as f:
        return re.search(r'^version\s*=\s*"([^"]+)"', f.read(), re.M).group(1)


def init_version():
    with open(os.path.join(PKG, "__init__.py"), encoding="utf-8") as f:
        m = re.search(r'"version"\s*:\s*\(\s*(\d+)\s*,\s*(\d+)\s*,\s*(\d+)\s*\)', f.read())
    return ".".join(m.groups()) if m else ""


def sha256_file(path):
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest().upper()


def collect(dll):
    """Return [(archive name, source path)] with the manifest at the zip root."""
    files = []
    for n in sorted(os.listdir(PKG)):
        p = os.path.join(PKG, n)
        if os.path.isfile(p) and not n.endswith(".pyc"):
            files.append((n, p))
    files.append(("lib/miyura.dll", dll))
    for n in ("default_presets.json", "naming_rules.json"):
        files.append(("presets/" + n, os.path.join(PRESETS, n)))
    files.append(("presets/ui_zh.json", os.path.join(PKG, "presets", "ui_zh.json")))
    return files


def verify_inputs(dll, files):
    mv, iv = manifest_version(), init_version()
    if mv != iv:
        raise RuntimeError(f"version mismatch: blender_manifest.toml={mv!r} vs __init__.py={iv!r}")
    for arc, src in files:
        if arc.endswith((".py", ".toml", ".txt", ".json")):
            raw = open(src, "rb").read()
            if b"\r\n" in raw:
                raise RuntimeError(f"{arc} contains CRLF line endings")
            txt = raw.decode("utf-8")
            if arc.endswith(".json"):
                json.loads(txt)
    lib = ctypes.CDLL(os.path.abspath(dll))
    for sym in ("miyura_rig_query_version", "miyura_rig_create", "miyura_rig_session_step_online", "miyura_rig_get_diag_colliders",
                "miyura_rig_session_get_cloth_debug_mesh", "miyura_rig_session_read_core_stats"):  # Rig ABI 2.0
        if not hasattr(lib, sym):
            raise RuntimeError(f"{dll} missing required export {sym}")


def build(dll, out):
    os.makedirs(out, exist_ok=True)
    files = collect(dll)
    verify_inputs(dll, files)
    zp = os.path.join(out, f"miyura_blender-{manifest_version()}-windows-x64.zip")
    with zipfile.ZipFile(zp, "w", zipfile.ZIP_DEFLATED) as z:
        for arc, src in files:
            zi = zipfile.ZipInfo(arc, (2020, 1, 1, 0, 0, 0))  # fixed timestamp: reproducible zip
            zi.compress_type, zi.external_attr = zipfile.ZIP_DEFLATED, 0o644 << 16
            with open(src, "rb") as f:
                z.writestr(zi, f.read())
    return zp


def build_bundle(zp, dll, out):
    ver = manifest_version()
    bname = f"Miyura-Blender-{ver}-测试分发包"
    bdir = os.path.join(out, bname)
    if os.path.isdir(bdir):
        shutil.rmtree(bdir)
    os.makedirs(bdir, exist_ok=True)
    ext_name = os.path.basename(zp)
    shutil.copy2(zp, os.path.join(bdir, ext_name))

    guide = f"""Miyura Rig for Blender v{ver}（Windows x64 测试分发包）
============================================================

一、要求
- Windows 64 位；Blender 4.5 LTS 及以上（4.5.5、5.3.1 已实测）。
- 不需要额外安装 Python 依赖。

二、安装
1. 把 `{ext_name}` 拖进 Blender 窗口并确认；或 编辑 → 偏好设置 → 获取扩展 → 右上角菜单 → 从磁盘安装。
2. 从旧版本升级后重启一次 Blender。

三、使用
1. 选中骨架（或蒙皮网格），按 N 打开侧栏「Miyura」页。
2. 「分析骨架」：自动识别头发/裙摆/丝带等链，并按蒙皮网格拟合头、躯干腿、上臂、前臂手四区碰撞体。
3. 「面料」选择布片面料（丝绸/雪纺、棉麻、牛仔/羊毛、皮革/甲片）；「实战工作流」里可调惯性缩放、预热步数、最大步长钳制，并可标记切镜帧（切镜帧重置动力学，避免拖尾）。
4. 「实时预览」边播边看；「烘焙」把结果写成关键帧；「清除烘焙」只删除 Miyura 写入的曲线。
5. 「导出 .miyura」把骨架、链与碰撞体写成紧凑的 v2 资产文件，可在其他宿主复用。
6. 「调试」里勾选「显示调试几何」可在视口看到四区碰撞体（头蓝、躯干腿绿、上臂黄、前臂手橙）、外推位移箭头（紫）和布片细分网格；不勾选时不做任何诊断查询。

四、反馈问题时请附上
- 模型类型与名称、是否带动作、「分析骨架」后的提示文字；
- 若闪退，附上 `%TEMP%\\blender.crash.txt`。
"""
    with open(os.path.join(bdir, "安装与测试说明.txt"), "w", encoding="utf-8", newline="\n") as f:
        f.write(guide)

    sums = (
        f"Miyura Rig Blender Extension v{ver}\n"
        f"Built: {datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')}\n\n"
        f"{sha256_file(zp)}  {ext_name} ({os.path.getsize(zp)} bytes)\n"
        f"{sha256_file(dll)}  lib/miyura.dll ({os.path.getsize(dll)} bytes)\n"
    )
    with open(os.path.join(bdir, "SHA256.txt"), "w", encoding="utf-8", newline="\n") as f:
        f.write(sums)

    bzp = os.path.join(out, bname + ".zip")
    with zipfile.ZipFile(bzp, "w", zipfile.ZIP_DEFLATED) as z:
        for fn in sorted(os.listdir(bdir)):
            fp = os.path.join(bdir, fn)
            zi = zipfile.ZipInfo(f"{bname}/{fn}", (2020, 1, 1, 0, 0, 0))
            zi.compress_type, zi.external_attr = zipfile.ZIP_DEFLATED, 0o644 << 16
            with open(fp, "rb") as f:
                z.writestr(zi, f.read())
    return bdir, bzp


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--dll", default=default_dll())
    ap.add_argument("--out", default=os.path.join(ROOT, "build", "dist"))
    ap.add_argument("--blender", default=os.environ.get("MIYURA_BLENDER_EXE", ""))
    ap.add_argument("--bundle", action="store_true", help="Also generate a ready-to-share tester distribution bundle")
    a = ap.parse_args()
    if not os.path.isfile(a.dll):
        print(f"missing {a.dll}\nrun tools\\build.cmd msvc Release first", file=sys.stderr)
        return 1
    zp = build(a.dll, a.out)
    print(f"DLL: {a.dll} ({os.path.getsize(a.dll)} bytes, SHA256={sha256_file(a.dll)})")
    print(f"ZIP: {zp} ({os.path.getsize(zp)} bytes, SHA256={sha256_file(zp)})")
    if a.bundle:
        bdir, bzp = build_bundle(zp, a.dll, a.out)
        print(f"BUNDLE DIR: {bdir}")
        print(f"BUNDLE ZIP: {bzp} ({os.path.getsize(bzp)} bytes, SHA256={sha256_file(bzp)})")
    if a.blender and os.path.isfile(a.blender):
        r = subprocess.run([a.blender, "--factory-startup", "--background", "--command", "extension", "validate", zp])
        return r.returncode
    print("MIYURA_BLENDER_EXE not set: skipped 'extension validate'")
    return 0


if __name__ == "__main__":
    sys.exit(main())
