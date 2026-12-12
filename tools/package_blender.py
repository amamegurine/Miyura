#!/usr/bin/env python3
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
        os.path.join(ROOT, "build", "msvc_tc44", "Release", "miyura.dll"),
        os.path.join(ROOT, "build", "msvc", "Release", "miyura.dll"),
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
    for sym in ("miyura_rig_create", "miyura_rig_session_step_online", "miyura_rig_set_chain_preset"):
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

一、系统与版本要求
- 操作系统：Windows 64 位
- Blender：4.4 或 4.5 LTS（已在 4.5.5 LTS 实测）
- 无需额外安装 Python 依赖或 VC 运行库（Blender 自带）

二、安装方法（二选一）
1. 直接把本目录内的 `{ext_name}` 拖进 Blender 窗口，点击确认安装；
2. 或在 Blender 菜单：编辑 → 偏好设置 → 获取扩展 → 右上角下拉 → 从磁盘安装 → 选择 `{ext_name}`。
* 注意：从旧版本升级安装后，建议重启一次 Blender，以确保扩展模块与内置求解库彻底刷新。
* 提示：请直接从资源管理器或快捷方式启动 blender.exe，避免从聊天软件受限环境拉起导致权限报错。

三、MMD 模型推荐流程（mmd_tools）
1. 新建场景，用 mmd_tools 导入 PMX 模型（保持默认缩放 0.08）；
2. 导入 VMD 动作；
3. 不要点击 mmd_tools 的「构建物理（Build Physics）」；
4. 在 3D 视图中选中模型网格、骨架或 MMD 根物体均可，按 N 打开右侧栏「Miyura」标签；
5. 按 ① → ⑤ 顺序操作：
   - ① 分析：点击「分析骨架」，自动识别 PMX 刚体链与身体碰撞体；
   - ② 分组与参数：点选分组可查看/切换预设（裙摆/长发/短发/马尾/饰品/胸部/丝带布条），微调后点「应用修改」即可生效；
   - ③ 碰撞：默认开启「自动防头发/丝带穿裙（兼容 YYB 等 PMX）」，对闭合裙环自动启用外层长发与丝带防穿插（内衬裙自动排除）；如个别模型需严格按 PMX 原始禁撞掩码运行，可取消勾选该兜底开关；
   - ④ 模拟预览：点「开始预览」后按空格播放实时预览（30 fps 场景按 60 Hz 参考物理速率自动跑 2 子步，并内置高速惯性限幅防高速穿模；预览中改参数点「应用修改」即时生效；插件会自动暂停场景中已隐藏的 MMD 刚体/关节依赖图更新并在停止预览时还原，如需更高帧率可勾选「预览加速」暂停细分/描边等重型修改器）；
   - ⑤ 烘焙：确认起止帧后点「烘焙到关键帧」（烘焙前会自动停止预览，写完关键帧即可正常渲染导出）；如需重调或取消烘焙，可随时点「清除烘焙关键帧」（只删除 Miyura 写入的物理曲线，不动 VMD 身体动画）。

四、无刚体模型流程（FBX / VRM 等）
- 导入模型与身体动画后，直接点「分析骨架」，插件会自动按蒙皮网格拟合身体碰撞体，后续步骤与 MMD 相同。

五、常见问题与避坑提示
1. 预览时头发不动或不停跳回原位：
   - 请检查时间线左下角「播放 → 同步」是否为「播放每一帧（Play Every Frame）」；若为丢帧或音画同步，面板 ④ 会显示红色提醒并提供「一键切为播放每一帧」按钮。
2. 删除 MMD 模型时 Blender 闪退：
   - 请勿在场景属性中点击「移除刚体世界」后再去大纲视图右键「删除层级」（这是 Blender 4.x 原生 Bullet 刚体约束析构空指针 Bug）；
   - 换模型测试建议直接「文件 → 新建」，或先删模型下的 `joints` 子集再删其余层级，并先点「停止预览」。
3. 反馈问题时建议附上：
   - 模型类型（PMX/FBX）与名称、是否带 VMD 动作、面板 ① 摘要截图；
   - 若发生闪退，请附上 `%TEMP%\\blender.crash.txt`。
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
