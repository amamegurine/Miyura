[English](README.md) | 简体中文 | [日本語](README.ja.md)

# Miyura

Miyura 给 3D 角色的头发、裙子、丝带、披风和饰品算物理。

它本身是一个 C 库，不绑定某个软件，可以接进自己的引擎或工具。Blender 和虚幻引擎 5 的插件是现成的：在 Blender 里导入带动作的模型，点一下分析，播放动画就能看到效果，满意了再烘焙成关键帧；在虚幻里是一个动画蓝图节点。

> [!NOTE]
> 还在开发中。接口、文件格式和效果都可能随版本变化，动作太大时也还会穿模，见[已知问题](#已知问题)。

| ![Soyogi-Chan 背着手左右拧身，双马尾和裙摆来回甩](assets/miyura_demo.gif) | ![同一段动作，叠上了骨架和碰撞体](assets/miyura_demo_bones.gif) |
|---|---|
| 头发和裙子由 Miyura 计算 | 白色是身体骨架，黄色是头发，粉色是裙子，蓝色是碰撞体 |

裙子和头发的参数调过，不是默认效果。右图没有画刘海的骨骼，也没有画头、脖子和手的碰撞体。

角色：Soyogi-Chan © amamegurine（模型不在仓库里）

[**演示网页**](https://utautai.org/miyura/zh/)：左右拖动中间的线，对比有没有 Miyura 的效果

- [特点](#特点)
- [支持的环境](#支持的环境)
- [已知问题](#已知问题)
- [在 Blender 里使用](#在-blender-里使用)
- [在虚幻引擎 5 里使用](#在虚幻引擎-5-里使用)
- [C 接口](#c-接口)
- [编译](#编译)
- [从 0.1.2 升级](#从-012-升级)
- [从 0.1.1 升级](#从-011-升级)
- [相关项目](#相关项目)
- [许可](#许可)

## 特点

- 不用自己摆刚体和关节。身体的碰撞体按网格自动生成，头发和裙子按骨骼名和骨架结构自动找，中文、日文、英文的骨骼名都认
- 裙子和披风当布料算，相邻的骨骼列连在一起，风吹过来会兜风。面料有丝绸、棉麻、牛仔、皮革四档可选
- 头发和丝带整条一起算，发根一动，甩动会一路传到发梢
- 有风，也能碰地面
- 同一份工程烘焙两次，结果完全一样，不用担心重新烘焙后镜头变了

在 i7-12700K 上，多数模型算一帧不到 1 毫秒，最重的要 8 毫秒左右，个别帧到过 16 毫秒。这只是物理的时间，不含渲染。

## 支持的环境

| | 版本 | 说明 |
|---|---|---|
| 系统 | Windows x64 | |
| Blender | 4.5 以上 | 0.1.3 在 4.5.5 上测过，5.3.1 是 0.1.2 时测的。面板只有中文 |
| 虚幻引擎 | 5.8 | 在 5.8.3 和 5.8.4 上测过，要自己编译 |
| 其他引擎或工具 | | 用 [C 接口](#c-接口)自己接 |

模型可以是 PMX、VRM（0.x 和 1.0）、FBX，只要在 Blender 里有骨架和蒙皮就行。

MikuMikuDance 还不支持，计划中。PMX 模型可以先导入 Blender 用。

## 已知问题

- 高踢、深弓步、全蹲时，裙子可能夹在腿中间，或者露出膝盖
- 深弓步时，有的裙子在膝盖附近会被拉长
- 裙骨列数少的短裙，迈开腿时大腿可能从两列之间穿出来
- 蓬起来的裙子用默认参数会塌下去，要在专业模式里选“布条”预设，把“重力缩放”调小
- 突然坐下时，裙子前片会插进腹部
- 拖在地上的头发和裙子，实际摩擦大约是设定值的两倍
- 腿从垂地的长发里扫过时，头发偶尔会被甩开
- 头发特别密的模型，急停后会抖一会儿
- 蹲住不动时，有的模型头发或饰品会抖，裙子会慢慢往上爬
- 默认参数下头发有点垂，甩得也有点开。嫌垂就把“飘逸”调高，嫌甩得开就把“甩动幅度上限”调小
- 虚幻里 Blend Weight 小于 1 时，分叉的头发会有一点错位

## 在 Blender 里使用

### 安装

从 [Releases](https://github.com/amamegurine/Miyura/releases) 下载 `miyura_blender-0.1.3-windows-x64.zip`，打开“编辑 > 偏好设置 > 获取扩展”，在右上角的菜单里选“从磁盘安装”。

装过旧版的话，先卸载旧版，重启 Blender，再装新的。

### 基本步骤

![Blender 里的 Miyura 面板](assets/blender_panel.png)

1. 导入模型和动作，选中骨架，在 3D 视图里按 `N`，打开 Miyura 标签页
2. 点“分析骨架”。“物理分组”里会列出找到的头发和裙子
3. 点“实时预览”，然后播放动画。面板提示会跳帧的话，点旁边的按钮改成逐帧播放，物理需要每一帧都算到
4. 在“物理手感”里调到满意
5. 点“烘焙动画”，结果会写成场景帧范围内的关键帧。不满意可以“清除烘焙”重来

头发和裙子的骨骼上不要有关键帧，动作做在头、腰这些身体骨骼上就行。模型如果有不等比的缩放，先应用缩放。

### 调手感

头发、丝带这类用四个选项：

| 选项 | 作用 |
|---|---|
| 硬 ↔ 软 | 越软摆得越慢 |
| 停得干脆 | 越高越不会来回晃 |
| 飘逸 | 越高越轻，也越容易跟着动作甩起来 |
| 甩动幅度上限 | 每一节最多能折多大的角度 |

裙子和披风选面料档就行，想细调再打开“专业模式”。

同一类的分组默认共用一套参数。只想改其中一组，先点“单独调这组”。

风和地面在“地面与风场”里打开。

### 识别错了怎么办

打开“专业模式”，在姿态模式里选中骨骼，用“选中骨加起点”补上漏掉的，用“排除选中骨”去掉不该动的，再分析一次。某一组不想让它碰身体，就取消“参与碰撞”。

骨骼名没有规律的模型，可以试试“纯拓扑识别”，它只看骨架结构和蒙皮。

### PMX 和 VRM

用 mmd_tools 导入 PMX 时，不要生成它自带的物理，直接分析。想沿用模型原来的刚体分组和关节，在专业模式里打开“PMX 刚体接管”，刚体的弹簧和阻尼数值不会搬过来。

VRM 可以在专业模式里打开“读取 VRM 弹簧骨”，选中原来的 `.vrm` 文件，弹簧骨和碰撞体会一起读进来。

### 切镜头

角色瞬移或者切镜头的那一帧，在专业模式里点“当前帧设切镜”，头发就不会被拖着甩过去。

更多参数见 [Blender 插件说明](hosts/blender/README.md)（英文）。

## 在虚幻引擎 5 里使用

先按[编译](#编译)装好工具，然后运行：

```bat
tools\build.cmd msvc Release
tools\build_ue5_plugin.cmd
```

1. 把 `build\ue5_pkg\MiyuraUE` 复制到项目的 `Plugins` 文件夹
2. 新建一个 Data Asset，类型选 Miyura Rig Asset，设好 Source Mesh，点 Analyze
3. 在动画蓝图里，把 Miyura Chain Physics 节点接在原来的姿势后面，Rig Asset 选刚才建的资产

头发的手感在 Rig Asset 的 Feel 里调，和 Blender 是同样的四项：Soft 是软硬，Settle 是停得干不干脆，Float 是飘逸，Swing Limit 是甩动幅度上限。裙子和披风在 Presets 里选面料。运行时改也会马上生效。

风、时间缩放和权重都是节点的输入。切镜头或者传送角色时，用 Reset Dynamics 重置一次。

引擎不在默认位置的话，先设好环境变量 `UE_ROOT`。更多说明见[虚幻插件说明](hosts/ue5/README.md)（英文）。

在 Blender 里调好的结果可以带到虚幻里：在专业模式里点“导出 .miyura”，再到虚幻的 Rig Asset 里导入。两边要是同一个模型。

## C 接口

需要 `miyura.dll` 和 `rig/presets/` 里的两个 JSON，头文件是 [miyura_rig.h](rig/include/miyura_rig/miyura_rig.h)，C 要用 C11 编译。下面省略了错误检查：

```c
#include "miyura_rig/miyura_rig.h"

MiyuraRigContext* rig;
miyura_rig_create(&rig);
miyura_rig_load_presets(rig, presets, presets_len, &err);
miyura_rig_load_rules(rig, rules, rules_len, &err);

/* 这里的程序是右手系、Y 向上、单位米。别的坐标系改 axis_map 和 unit_scale */
MiyuraRigHostConvention host = {sizeof host};
host.axis_map[0] = host.axis_map[4] = host.axis_map[8] = 1.0;
host.unit_scale = 1.0;
miyura_rig_set_host_convention(rig, &host, &err);

MiyuraRigSkeletonDesc skeleton = {sizeof skeleton};
skeleton.bone_count = bone_count;
skeleton.bones = bones;                  /* 名字和父骨骼 */
skeleton.rest_matrices = rest;           /* 每根骨骼一个 4x4，按行存 */
skeleton.head_positions = heads;
skeleton.tail_positions = tails;
miyura_rig_load_skeleton(rig, &skeleton, &err);

miyura_rig_discover_chains(rig, 0, &err);
MiyuraRigBuildOptions options = {sizeof options};
miyura_rig_build_model(rig, &options, &err);

MiyuraRigSessionConfig config;
MiyuraRigSession* session;
miyura_rig_session_config_default(&config);
miyura_rig_session_create(rig, &config, &session, &err);

/* 每一帧：传入动画的骨骼矩阵，得到物理骨骼的局部旋转 */
MiyuraRigStepOptions step;
miyura_rig_step_options_default(&step);
step.dt_seconds = dt;
step.frame_index = frame;
miyura_rig_session_step_online(session, matrices, NULL, &step, rotations, positions, &err);
```

想让碰撞体贴合网格，在找链之前再调用 `miyura_rig_set_skin`。输出的每一行对应哪根骨骼，用 `miyura_rig_session_get_output_bones` 查。能直接编译的完整例子在 [test_rig_abi_c.c](tests/test_rig_abi_c.c)。

只想要求解器，不需要识别骨架的话，用 `miyura_kernel.dll` 和 [miyura.h](include/miyura/miyura.h)。

## 编译

需要：

- Visual Studio 2022，带 C++ 桌面开发
- CMake 3.20 以上
- Python 3，跑 Blender 部分的测试还要 NumPy

```bat
tools\build.cmd msvc Release
```

这会编译全部内容并跑一遍测试，DLL 在 `build\msvc\Release` 里。把 `msvc` 换成 `clang` 就用 clang-cl 编译。

之后运行 `tools\package_blender.cmd`，可以自己打 Blender 的安装包，zip 在 `build\dist` 里。

## 从 0.1.2 升级

- 头发夹在手臂和身体之间，或者弯到幅度上限又碰到身体时，不再抖个不停，也穿得更浅
- 高踢后，裙子不容易再卡在两腿中间
- 能认出更多头发和裙子，左右两边的发梢也更对称。认不出身体的骨架，不会再把手脚当成头发
- 虚幻里，每列只有一两节骨骼的短裙不再是僵的
- 效果和 0.1.2 会有些不同，做到一半的镜头建议继续用 0.1.2 做完
- 0.1.2 的 `.miyura` 能打开，要用上识别和裙子的改进，需要重新分析再导出。少数精简资产会被拒绝（426），也是重新导出。0.1.3 导出的文件，0.1.2 打不开
- 直接用 `miyura.h` 的程序要换上新的头文件重新编译，`MiyuraChainNodeDesc` 变大了

## 从 0.1.1 升级

- 头发改成整条一起算，裙子和披风改成了布料，效果会和以前不一样
- 身体停下后，头发和裙子也会停下来，不再一直飘
- 用 Blender 打开旧工程时，面板会提示发现 0.1.1 的数据，点“迁移 0.1.1 数据”就行，原来的数据会留在场景里
- 新的 `.miyura` 文件是 `miyura.asset/3`。v2 的文件照常能用，v1 需要迁移
- 做到一半的镜头，建议继续用 0.1.1 做完

## 相关项目

- [MMDKit](https://github.com/amamegurine/MMDKit)：在虚幻引擎 5.8 里做 MMD 视频的工具包，可以把 Miyura 节点算出的头发和裙子录下来，检查后烘焙成动画

## 许可

| 内容 | 许可 |
|---|---|
| 求解器、虚幻插件、测试和工具 | MPL-2.0 |
| 头文件、schema、示例和预设 | MIT |
| Blender 插件 | GPL-3.0-or-later |
| 文档 | CC-BY-4.0 |
| `assets/` 里的动图和截图 | 保留所有权利 |

详见 [COPYRIGHT.md](COPYRIGHT.md)。
