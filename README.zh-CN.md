[English](README.md) | 简体中文 | [日本語](README.ja.md)

# Miyura

Miyura 是确定性的角色次级运动求解器，用于头发、裙摆、饰品等骨骼链。相同输入得到逐位相同的输出，MSVC 与 clang-cl 构建之间、状态保存再恢复之后都成立。

状态：开发预览。项目仍在开发中，之后会继续发版。C ABI、资产格式和数值输出在版本之间可能变化。

## 确定性

- 严格浮点：`/fp:precise`，不开快速数学，不收缩为 FMA。`no_fma_instructions` 测试用 `dumpbin` 检查两个 DLL。
- 超越函数由库自己实现，不取自 C 运行库。
- 求解不依赖未初始化内存、哈希表顺序、指针值、时钟、随机数和线程调度。
- 每个实例的全部状态在一块连续内存里。没有全局可变状态，库不创建线程。
- 扩展全部关闭时，输出与基础行为逐位相同。

测试集与 `tests/data/golden_v1/` 中的黄金数据比对。`tools/xplat_check.cmd` 分别用 MSVC 和 clang-cl 构建同一个驱动程序运行，让两边互相从对方的快照续跑，再比较输出哈希。

## 库

| 库 | 头文件 | 用途 |
|---|---|---|
| `miyura_kernel.dll` | `include/miyura/miyura.h` | 求解器：创建模型、单实例与批量步进、状态保存 / 读取 / 比较、时间适配 |
| `miyura.dll` | `rig/include/miyura_rig/miyura_rig.h` | kernel 之上的对接层：宿主坐标转换、骨架载入、链发现与预设、碰撞体映射与网格拟合、逐帧步进与离线烘焙、`.miyura` 读写 |

两个库都是 C11 ABI：不透明句柄、首字段记录自身大小的结构体、错误码。`miyura.dll` 静态链接了 kernel，对接宿主时随附 `miyura.dll` 和 `rig/presets/` 中的预设 JSON 即可。自己构建求解模型的话，可以直接用 `miyura_kernel.dll`。求解器内部使用右手、+Y 向上、以米为单位的坐标系；经 rig 对接时，由 `miyura_rig_set_host_convention` 从宿主约定转换过来。

## 宿主插件

| 路径 | 宿主 | 许可 |
|---|---|---|
| [`hosts/blender/`](hosts/blender/) | Blender 4.4 及以上：扩展，视口实时预览与离线烘焙成关键帧 | GPL-3.0-or-later |
| [`hosts/ue5/`](hosts/ue5/) | Unreal Engine 5.8：动画图节点插件，附测试工程 | MPL-2.0 |

两个插件都是薄层，只负责读写宿主数据和界面，求解全部在 `miyura.dll` 里完成。构建和安装步骤见各目录的 README。

## 构建

需要：

- Windows x64
- Visual Studio 2022，装“使用 C++ 的桌面开发”工作负载（Build Tools 也可以）；用 clang-cl 还要装 C++ Clang 工具组件
- CMake 3.20 或更高
- Python 3（可选，只有 `tools/` 和 `rig/tools/` 里的脚本用到）

`tools\build.cmd` 完成配置、构建并运行全部测试：

```bat
tools\build.cmd msvc Release
tools\build.cmd clang Release
```

参数：工具链（`msvc` 或 `clang`，默认 `msvc`）、配置（`Release` 或 `Debug`，默认 `Release`）、构建目录（默认 `build\<工具链>`）。DLL 和导入库输出到 `build\msvc\Release\` 或 `build\clang\`，静态库 `miyura_static.lib`、`miyura_rig_static.lib` 也会一并生成。

`bench_rig_session` 是性能基准，带 `perf` 标签。跳过它运行测试：`ctest --test-dir build\msvc -C Release -LE perf`。

两种工具链都构建后，可以做跨编译器检查：

```bat
tools\xplat_check.cmd build\msvc\Release build\clang build\xplat
```

## 目录

| 路径 | 内容 |
|---|---|
| `include/miyura/` | kernel 头文件 |
| `src/` | kernel 实现与数学函数 |
| `rig/include/miyura_rig/` | rig 头文件 |
| `rig/src/` | rig 实现 |
| `rig/presets/` | 默认预设与骨骼命名规则（JSON） |
| `rig/bench/` | rig 性能基准 |
| `rig/tools/`、`rig/TEST_VECTORS.md` | rig 测试向量的独立推导 |
| `schemas/` | `.miyura` 的 JSON Schema |
| `examples/` | `.miyura` 示例 |
| `hosts/blender/`、`hosts/ue5/` | 宿主插件 |
| `tests/` | 测试与黄金数据 |
| `tools/` | 构建脚本、FMA 检查、跨编译器检查、生成脚本 |

## 上手

- 接口：[`include/miyura/miyura.h`](include/miyura/miyura.h)、[`rig/include/miyura_rig/miyura_rig.h`](rig/include/miyura_rig/miyura_rig.h)
- 资产格式：[`schemas/miyura.asset.v1.schema.json`](schemas/miyura.asset.v1.schema.json)，单链示例见 [`examples/minimal.miyura`](examples/minimal.miyura)。schema 只管结构，取值范围在载入时检查。
- 用法示例：`tests/rig_synth.h` 通过公开头文件走完建模步骤，`tests/test_rig_abi_c.c` 用纯 C 调用 rig（上下文、规则、预设）

用 rig 对接宿主时，一般按以下顺序调用：

```c
miyura_rig_create
miyura_rig_load_rules / miyura_rig_load_presets   /* 载入 rig/presets/ 中的 JSON */
miyura_rig_set_host_convention
miyura_rig_load_skeleton
miyura_rig_set_candidates                         /* 可先调用 miyura_rig_suggest_candidates */
miyura_rig_discover_chains
miyura_rig_group_chains
miyura_rig_set_collider_prims                     /* 可选，与下面两步一起 */
miyura_rig_select_colliders
miyura_rig_run_preflight
miyura_rig_build_model
miyura_rig_session_create
miyura_rig_session_step_online                    /* 每帧一次；整段烘焙用 miyura_rig_session_bake_offline */
```

重新调用前面的建模步骤，后面各步的结果会作废。

## 许可

| 文件 | 许可证 |
|---|---|
| `src/`、`rig/src/`、`rig/bench/`、`rig/tools/`、`tests/`、`tools/`、`CMakeLists.txt` | MPL-2.0 |
| `include/miyura/`、`rig/include/miyura_rig/`、`schemas/`、`examples/`、`rig/presets/` | MIT |
| `rig/src/casefold_cs_table.inc` | MPL-2.0 AND Unicode-3.0 |
| `hosts/blender/` | GPL-3.0-or-later |
| `hosts/ue5/` | MPL-2.0 |
| `README*.md`、`COPYRIGHT.md` | CC-BY-4.0 |

源文件头部有 SPDX 标识，其余文件由 `REUSE.toml` 声明。详见 [COPYRIGHT.md](COPYRIGHT.md) 与 [LICENSES/](LICENSES/)。
