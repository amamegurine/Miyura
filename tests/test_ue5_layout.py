# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
"""UE5 宿主插件的目录与约束检查（不依赖 UE 安装）：
  - MiyuraUE.uplugin 是合法 JSON，列出的模块都有对应的 Build.cs
  - 第三方库模块是 External，引用 miyura.dll / miyura.lib，二进制由 .gitignore 排除
  - 宿主源码不得直接调用核心 ABI，也不得重编 rig 源码
  - 构建脚本引用 RunUAT BuildPlugin 且输出在 build 目录下
  - 源文件 LF 换行
  - Rig ABI 2.0：宿主源码只调用公开头文件里存在的 miyura_rig_* 函数与 MIYURA_RIG_* 常量；胶水头只依赖公开头文件
  - 暂存副本（miyura_rig.h、default_presets.json、naming_rules.json）与仓库原件逐字节一致；插件内没有旧名残留
  - 插件版本 0.1.2
"""
import json
import os
import re
import sys

root = os.path.abspath(sys.argv[1] if len(sys.argv) > 1 else os.path.join(os.path.dirname(__file__), ".."))
plugin_dir = os.path.join(root, "hosts", "ue5", "MiyuraUE")
fails = []


def check(cond, msg):
    if not cond:
        fails.append(msg)
        print("FAIL:", msg)


def read(p):
    with open(p, encoding="utf-8", newline="") as f:
        return f.read()


up = json.loads(read(os.path.join(plugin_dir, "MiyuraUE.uplugin")))
mods = {m["Name"]: m for m in up.get("Modules", [])}
check({"MiyuraRuntime", "MiyuraEditor"} <= set(mods), "uplugin must list MiyuraRuntime and MiyuraEditor")
check(mods.get("MiyuraRuntime", {}).get("Type") == "Runtime", "MiyuraRuntime must be Runtime")
for name in list(mods) + ["MiyuraRig"]:
    found = [os.path.join(dp, f) for dp, _, fs in os.walk(os.path.join(plugin_dir, "Source")) for f in fs if f == name + ".Build.cs"]
    check(len(found) == 1, name + ".Build.cs must exist exactly once")

tp = read(os.path.join(plugin_dir, "Source", "ThirdParty", "MiyuraRig", "MiyuraRig.Build.cs"))
check("ModuleType.External" in tp and "miyura.lib" in tp and "miyura.dll" in tp, "MiyuraRig.Build.cs must be External and use miyura.lib/.dll")
check("PublicDelayLoadDLLs" in tp and "RuntimeDependencies" in tp, "MiyuraRig.Build.cs must delay-load and stage the DLL")

ign = read(os.path.join(root, "hosts", "ue5", ".gitignore"))
for pat in ("ThirdParty/MiyuraRig/bin/", "ThirdParty/MiyuraRig/lib/", "Binaries/"):
    check(pat in ign, ".gitignore must exclude " + pat)

bad = [
    (r"miyura/miyura\.h", "must not include the core header"),
    (r"\bmiyura_(step|advance_time|create|update_params)\b", "must not call the core ABI directly"),
]
skip = {os.path.join(plugin_dir, "Source", "ThirdParty", "MiyuraRig", d) for d in ("include", "lib", "bin")}
skip |= {os.path.join(plugin_dir, d) for d in ("Binaries", "Intermediate", "Resources")}
for dp, dns, fs in os.walk(plugin_dir):
    dns[:] = [d for d in dns if os.path.join(dp, d) not in skip]  # 脚本复制进来的第三方文件不检查
    for f in fs:
        p = os.path.join(dp, f)
        if not f.endswith((".h", ".cpp", ".cs", ".uplugin")):
            continue
        txt = read(p)
        rel = os.path.relpath(p, root)
        check("\r" not in txt, rel + " must use LF line endings")
        if f.endswith((".h", ".cpp")):
            for rx, why in bad:
                check(re.search(rx, txt) is None, rel + ": " + why)

script = read(os.path.join(root, "tools", "build_ue5_plugin.cmd"))
check("RunUAT.bat" in script and "BuildPlugin" in script and "-TargetPlatforms=Win64" in script, "build script must call RunUAT BuildPlugin Win64")
check("build\\ue5_pkg" in script, "build script must package under build\\ue5_pkg")
check('"BUILD_DIR=%ROOT%\\build\\msvc"' in script and '"REL=%BUILD_DIR%\\Release"' in script and "MIYURA_BUILD_DIR" in script
      and "tools\\build.cmd" in script,
      "build script must default to build\\msvc\\Release (MIYURA_BUILD_DIR overrides), check the DLL and hint tools\\build.cmd")

# ---- Rig ABI 2.0 surface: only functions and constants the public header declares
header = read(os.path.join(root, "rig", "include", "miyura_rig", "miyura_rig.h"))
declared_fns = set(re.findall(r"\b(miyura_rig_[a-z0-9_]+)\s*\(", header))
declared_consts = set(re.findall(r"#\s*define\s+(MIYURA_RIG_[A-Z0-9_]+)", header))
glue_dir = os.path.join(plugin_dir, "Source", "MiyuraRuntime")
for dp, _, fs in os.walk(os.path.join(plugin_dir, "Source")):
    if os.sep + "ThirdParty" in dp:
        continue
    for f in fs:
        if not f.endswith((".h", ".cpp")):
            continue
        txt = read(os.path.join(dp, f))
        rel = os.path.relpath(os.path.join(dp, f), root)
        for fn in sorted(set(re.findall(r"\b(miyura_rig_[a-z0-9_]+)\s*\(", txt))):
            check(fn in declared_fns, rel + ": " + fn + " is not part of Rig ABI 2.0")
        for c in sorted(set(re.findall(r"\b(MIYURA_RIG_[A-Z0-9_]+)\b", txt))):
            check(c in declared_consts, rel + ": " + c + " is not defined by the public rig header")

glue = read(os.path.join(glue_dir, "Public", "MiyuraRigGlue.h"))
includes = re.findall(r'#\s*include\s*[<"]([^>"]+)[>"]', glue)
std_ok = {"algorithm", "cfloat", "cmath", "cstdint", "cstdio", "cstring", "string", "unordered_map", "utility", "vector"}
for inc in includes:
    check(inc in std_ok or inc == "miyura_rig/miyura_rig.h", "MiyuraRigGlue.h may include only the public rig header and the standard library: " + inc)
check("miyura_rig/miyura_rig.h" in includes, "MiyuraRigGlue.h must include the public rig header")
check("UE_LOG" not in glue and "CoreMinimal" not in glue, "MiyuraRigGlue.h must stay engine independent")
check(re.search(r'"VersionName"\s*:\s*"0\.1\.2"', read(os.path.join(plugin_dir, "MiyuraUE.uplugin"))) is not None, "uplugin VersionName must be 0.1.2")

# ---- staged third-party copies must be byte-identical to the originals (they are produced by tools\build_ue5_plugin.cmd stage)
staged = [
    (os.path.join(plugin_dir, "Source", "ThirdParty", "MiyuraRig", "include", "miyura_rig", "miyura_rig.h"),
     os.path.join(root, "rig", "include", "miyura_rig", "miyura_rig.h")),
    (os.path.join(plugin_dir, "Resources", "Presets", "default_presets.json"), os.path.join(root, "rig", "presets", "default_presets.json")),
    (os.path.join(plugin_dir, "Resources", "Presets", "naming_rules.json"), os.path.join(root, "rig", "presets", "naming_rules.json")),
]
for copy, original in staged:
    if not os.path.exists(copy):
        print("note: not staged:", os.path.relpath(copy, root))
        continue
    with open(copy, "rb") as a, open(original, "rb") as b:
        check(a.read() == b.read(), os.path.relpath(copy, root) + " differs from " + os.path.relpath(original, root))

# ---- no old-name residue anywhere in the plugin tree (file names or text)
old = "soy" + "ogi"
for dp, dns, fs in os.walk(plugin_dir):
    for f in fs + dns:
        check(old not in f.lower(), "old-name residue in file name: " + os.path.relpath(os.path.join(dp, f), root))
    for f in fs:
        if f.lower().endswith((".h", ".cpp", ".cs", ".uplugin", ".json", ".ini", ".md", ".txt", ".cmd")):
            check(old not in read(os.path.join(dp, f)).lower(), "old-name residue in " + os.path.relpath(os.path.join(dp, f), root))

print("test_ue5_layout:", "FAILED" if fails else "ok")
sys.exit(1 if fails else 0)
