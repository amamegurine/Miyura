[English](README.md) | 简体中文 | [日本語](README.ja.md)

# Miyura

给 3D 角色的头发和裙子算物理。有 Blender 插件和虚幻 5 插件，也可以当 C 库用。

> [!NOTE]
> 还在开发中。接口、文件格式和效果都可能随版本变化，动作太大时也还会穿模。

![Soyogi-Chan 跑过来停下，转一圈，头发和裙子跟着动](assets/miyura_demo.gif)

角色：Soyogi-Chan © amamegurine（模型不在仓库里）

## 功能

- 头发、丝带、饰品、裙子、披风都能算
- 自动从骨架里找头发和裙子，自动生成身体碰撞体，找错了可以手动改
- 裙子和披风按布料算，可以选丝绸、棉麻、牛仔、皮革
- 支持 PMX、VRM 和 FBX 模型
- 风和地面碰撞
- 在 Blender 里实时预览，也可以烘焙成关键帧
- 同样的输入，每次算出来的结果完全一样

在 i7-12700K 上，多数模型算一帧不到 1 毫秒，最重的要 8 毫秒左右。

## 支持的环境

- Windows x64
- Blender 4.5 以上，在 4.5.5 和 5.3.1 上测过，面板只有中文
- 虚幻引擎 5.8

MikuMikuDance 还不支持，计划中。PMX 模型可以先导入 Blender 用。

## Blender

1. 从 [Releases](https://github.com/amamegurine/Miyura/releases) 下载 `miyura_blender-0.1.2-windows-x64.zip`，在 Blender 的“偏好设置 > 获取扩展”里选“从磁盘安装”。装过旧版的先卸载，再重启 Blender
2. 导入带动作的模型，选中骨架，按 `N` 打开 Miyura 面板
3. 点“分析骨架”，再点“实时预览”
4. 觉得可以了就点“烘焙动画”

用 mmd_tools 导入的模型，不要生成它自带的物理。

参数说明和 0.1.1 工程的迁移见 [hosts/blender](hosts/blender/README.md)。

## 虚幻引擎 5

插件要自己编译，需要的工具见[编译和测试](#编译和测试)。

```bat
tools\build.cmd msvc Release
tools\build_ue5_plugin.cmd
```

1. 把 `build\ue5_pkg\MiyuraUE` 复制到项目的 `Plugins` 文件夹
2. 新建一个 Miyura Rig Asset，设好 Source Mesh，点 Analyze
3. 在动画蓝图里加 Miyura Chain Physics 节点，选刚才的资产

详细说明见 [hosts/ue5](hosts/ue5/README.md)。

## C 接口

用 `miyura.dll` 和 `rig/presets/` 里的预设就能接到自己的程序里，头文件是 [miyura_rig.h](rig/include/miyura_rig/miyura_rig.h)。大致的调用顺序：

```c
miyura_rig_create
miyura_rig_load_rules / miyura_rig_load_presets   /* rig/presets/ 里的 JSON */
miyura_rig_set_host_convention                    /* 坐标轴、单位、矩阵顺序 */
miyura_rig_load_skeleton
miyura_rig_set_world_up
miyura_rig_set_skin                               /* 可选，用网格生成身体碰撞体 */
miyura_rig_discover_chains
miyura_rig_build_model
miyura_rig_session_config_default
miyura_rig_session_create
miyura_rig_session_step_online                    /* 每帧调用一次 */
```

[test_rig_abi_c.c](tests/test_rig_abi_c.c) 里有纯 C 的例子。只想用求解器的话，看 [miyura.h](include/miyura/miyura.h)。

## 编译和测试

需要 Visual Studio 2022（C++ 桌面开发）、CMake 3.20 以上和 Python 3。

`tools\build.cmd` 会编译并跑一遍测试，第一个参数可以是 `msvc` 或 `clang`。Blender 部分的测试需要 NumPy。要自己打 Blender 的安装包，再运行 `tools\package_blender.cmd`，zip 在 `build\dist` 里。

## 0.1.2 更新

- 头发改成整条一起算
- 裙子和披风改用布料求解
- 身体停下后，头发和裙子也会停下来
- 格式升级到 `miyura.asset/3`，v2 的文件照常能用，v1 需要迁移

## 已知问题

- 高踢、深弓步、全蹲时，裙子可能夹在腿中间，或者露出膝盖
- 深弓步时，有的裙子在膝盖附近会被拉长
- 头发特别密的模型，急停后会抖一会儿
- 默认参数下头发有点垂，甩得也有点开
- 虚幻里 Blend Weight 小于 1 时，分叉的头发会有一点错位

## 许可

源码是 MPL-2.0，头文件、schema、示例和预设是 MIT，Blender 插件是 GPL-3.0-or-later，文档是 CC-BY-4.0。演示动图保留所有权利。详见 [COPYRIGHT.md](COPYRIGHT.md)。
