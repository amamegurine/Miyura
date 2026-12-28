English | [简体中文](README.zh-CN.md) | [日本語](README.ja.md)

# Miyura

Miyura is a physics solver for the hair, skirts, ribbons, capes and accessories of 3D characters.

It is a C library that is not tied to any one program, so you can use it in your own engine or tools. Plugins for Blender and Unreal Engine 5 are included. In Blender you import a model with its animation, click analyze, play the timeline to see the result, and bake it to keyframes when you like it. In Unreal it is a node in the Animation Blueprint.

> [!NOTE]
> Still in development. The API, file format and results may change between versions, and big movements can still clip. See [Known issues](#known-issues).

| ![Soyogi-Chan twists from side to side with her hands behind her back, twintails and skirt swinging](assets/miyura_demo.gif) | ![The same motion with the skeleton and the colliders drawn on top](assets/miyura_demo_bones.gif) |
|---|---|
| Hair and skirt are computed by Miyura | White: body skeleton. Yellow: hair. Pink: skirt. Blue: colliders |

The hair and skirt settings are tuned, not the defaults. The right picture leaves out the bones of the fringe and the colliders of the head, neck and hands.

Character: Soyogi-Chan © amamegurine (the model is not in this repository)

[**Demo page**](https://utautai.org/miyura/en/): drag the line to compare with and without Miyura

- [Features](#features)
- [Requirements](#requirements)
- [Known issues](#known-issues)
- [Using it in Blender](#using-it-in-blender)
- [Using it in Unreal Engine 5](#using-it-in-unreal-engine-5)
- [C API](#c-api)
- [Building](#building)
- [Upgrading from 0.1.2](#upgrading-from-012)
- [Upgrading from 0.1.1](#upgrading-from-011)
- [Related projects](#related-projects)
- [License](#license)

## Features

- No rigid bodies or joints to set up. Body colliders are made from the mesh, and hair and skirts are found by bone name and skeleton structure. Chinese, Japanese and English bone names are recognized
- Skirts and capes are simulated as cloth. Neighboring bone columns are tied together and catch the wind. Pick silk, cotton, denim or leather
- A strand of hair is solved in one piece, so a swing at the root travels all the way to the tip
- Wind and ground collision
- Baking the same project twice gives exactly the same result, so a shot does not change when you bake it again

On an i7-12700K most models take less than 1 ms per frame, the heaviest about 8 ms, with single frames up to 16 ms. That is the physics only, without rendering.

## Requirements

| | Version | |
|---|---|---|
| System | Windows x64 | |
| Blender | 4.5 or later | 0.1.3 is tested on 4.5.5. 5.3.1 was last tested with 0.1.2. The panel is in Chinese only |
| Unreal Engine | 5.8 | Tested on 5.8.3 and 5.8.4. You have to build the plugin yourself |
| Other engines and tools | | Through the [C API](#c-api) |

Models can come from PMX, VRM (0.x and 1.0) or FBX. Anything with an armature and a skinned mesh in Blender should work.

MikuMikuDance is not supported yet, but planned. For now you can import PMX models into Blender.

## Known issues

- In high kicks, deep lunges and full squats a skirt can get stuck between the legs or show the knees
- Some skirts stretch near the knee in deep lunges
- On short skirts with few bone columns, a thigh can come through between two columns when the character steps wide
- Puffy skirts sag with the default settings. In 专业模式 (pro mode), pick the 布条 preset and lower 重力缩放
- When a character suddenly sits down, the front of the skirt goes into the belly
- Hair and skirts that drag on the ground get about twice the friction you set
- Long hair on the ground is now and then flung away when a leg sweeps through it
- Very dense hair can shake for a moment after a sudden stop
- While a character holds a squat, hair or accessories can shake on some models, and a skirt can slowly creep up
- With the default settings hair hangs a bit low and swings a bit wide. Raise 飘逸 if it hangs too low, lower 甩动幅度上限 if it swings too far
- In Unreal, branching strands are slightly off when Blend Weight is below 1

## Using it in Blender

### Installing

Download `miyura_blender-0.1.3-windows-x64.zip` from [Releases](https://github.com/amamegurine/Miyura/releases). In Blender open `Edit > Preferences > Get Extensions` and choose `Install from Disk` in the menu at the top right.

If you have an older version, remove it and restart Blender before installing the new one.

### Basic steps

![The Miyura panel in Blender](assets/blender_panel.png)

1. Import the model and its animation, select the armature, press `N` in the 3D viewport and open the Miyura tab
2. Click 分析骨架 (analyze). The hair and skirts it found are listed under 物理分组 (groups)
3. Click 实时预览 (live preview) and play the timeline. If the panel warns about skipped frames, click the button next to the warning. The physics needs every frame
4. Adjust the feel under 物理手感
5. Click 烘焙动画 (bake). The result is written as keyframes over the scene's frame range. 清除烘焙 (clear bake) removes them again

The hair and skirt bones should not have keyframes of their own. Animate the body: head, hips and so on. If the model has a non-uniform scale, apply it first.

### Adjusting the feel

Hair and ribbons have four settings:

| Setting | |
|---|---|
| 硬 ↔ 软 (stiff to soft) | Softer hair swings more slowly |
| 停得干脆 (settle) | Higher values stop without swinging back and forth |
| 飘逸 (float) | Higher values feel lighter and follow the movement with a wider swing |
| 甩动幅度上限 (swing limit) | How far each segment may bend |

For skirts and capes, choose a fabric. The detailed settings are in 专业模式 (pro mode).

Groups of the same kind share their settings. To change only one of them, click 单独调这组 first.

Wind and ground are under 地面与风场.

### When it picks the wrong bones

Turn on 专业模式 (pro mode) and select bones in pose mode. 选中骨加起点 adds a chain it missed, 排除选中骨 leaves out one that should not move. Then analyze again. To stop a group from colliding with the body, untick 参与碰撞.

If the bone names make no sense, try 纯拓扑识别. It looks only at the skeleton and the skin weights.

### PMX and VRM

When you import a PMX model with mmd_tools, don't build its physics. Just analyze. To keep the rigid body groups and joints of the model, turn on PMX 刚体接管 in pro mode. The spring and damping values of the rigid bodies are not carried over.

For VRM, turn on 读取 VRM 弹簧骨 in pro mode and pick the original `.vrm` file to read its spring bones and colliders.

### Cuts

On a frame where the character teleports or the camera cuts, click 当前帧设切镜 in pro mode. Otherwise the hair gets dragged across.

All settings are described in the [add-on README](hosts/blender/README.md).

## Using it in Unreal Engine 5

Install the tools listed under [Building](#building), then run:

```bat
tools\build.cmd msvc Release
tools\build_ue5_plugin.cmd
```

1. Copy `build\ue5_pkg\MiyuraUE` to the `Plugins` folder of your project
2. Create a Data Asset of the class Miyura Rig Asset, set its Source Mesh and press Analyze
3. In the Animation Blueprint, put a Miyura Chain Physics node after your pose and set its Rig Asset

Adjust the feel of the hair under Feel in the Rig Asset. It has the same four settings as Blender: Soft, Settle, Float and Swing Limit. For skirts and capes, choose a fabric under Presets. Changes show up right away, also while playing.

Wind, time scale and blend weight are inputs of the node. Use Reset Dynamics on camera cuts and teleports.

If the engine is not in the default location, set the environment variable `UE_ROOT`. There is more in the [plugin README](hosts/ue5/README.md).

You can take a setup from Blender to Unreal. Click 导出 .miyura in pro mode, then import the file in the Rig Asset. Both sides need the same model.

## C API

You need `miyura.dll` and the two JSON files in `rig/presets/`. The header is [miyura_rig.h](rig/include/miyura_rig/miyura_rig.h). In C, compile it as C11. Error checks are left out here:

```c
#include "miyura_rig/miyura_rig.h"

MiyuraRigContext* rig;
miyura_rig_create(&rig);
miyura_rig_load_presets(rig, presets, presets_len, &err);
miyura_rig_load_rules(rig, rules, rules_len, &err);

/* This program is right-handed, Y up, in metres. For others, change axis_map and unit_scale */
MiyuraRigHostConvention host = {sizeof host};
host.axis_map[0] = host.axis_map[4] = host.axis_map[8] = 1.0;
host.unit_scale = 1.0;
miyura_rig_set_host_convention(rig, &host, &err);

MiyuraRigSkeletonDesc skeleton = {sizeof skeleton};
skeleton.bone_count = bone_count;
skeleton.bones = bones;                  /* name and parent */
skeleton.rest_matrices = rest;           /* one 4x4 per bone, row-major */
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

/* Every frame: animated bone matrices in, local rotations of the simulated bones out */
MiyuraRigStepOptions step;
miyura_rig_step_options_default(&step);
step.dt_seconds = dt;
step.frame_index = frame;
miyura_rig_session_step_online(session, matrices, NULL, &step, rotations, positions, &err);
```

To fit the colliders to the mesh, call `miyura_rig_set_skin` before looking for chains. `miyura_rig_session_get_output_bones` tells you which bone each output row belongs to. A complete example that compiles is in [test_rig_abi_c.c](tests/test_rig_abi_c.c).

If you only want the solver and build the model yourself, use `miyura_kernel.dll` and [miyura.h](include/miyura/miyura.h).

## Building

You need:

- Visual Studio 2022 with the C++ desktop workload
- CMake 3.20 or later
- Python 3, and NumPy for the Blender tests

```bat
tools\build.cmd msvc Release
```

This builds everything and runs the tests. The DLLs end up in `build\msvc\Release`. Use `clang` instead of `msvc` to build with clang-cl.

To package the Blender add-on yourself, run `tools\package_blender.cmd` afterwards. The zip ends up in `build\dist`.

## Upgrading from 0.1.2

- Hair caught between an arm and the body, or bent to its swing limit against the body, no longer keeps shaking, and goes in less deep
- After a high kick a skirt is less likely to stay stuck between the legs
- More hair and skirts are found, and the ends of left and right strands match better. When the body is not recognised, arms and legs are no longer taken for hair
- In Unreal, short skirts with only one or two bones per column are no longer stiff
- Results differ a little from 0.1.2. If a shot is half done, finish it with 0.1.2
- `.miyura` files from 0.1.2 open. To get the better recognition and skirts, analyze again and export again. A few compact files are refused (426) and need a new export too. Files from 0.1.3 do not open in 0.1.2
- Programs that use `miyura.h` directly have to be rebuilt with the new header: `MiyuraChainNodeDesc` has grown

## Upgrading from 0.1.1

- Hair strands are solved in one piece now, and skirts and capes became cloth, so the motion will look different
- Hair and skirts settle when the body stops instead of floating on
- When you open an old project in Blender, the panel says it found 0.1.1 data. Click 迁移 0.1.1 数据 to convert it. The original data stays in the scene
- New `.miyura` files are `miyura.asset/3`. v2 files still work, v1 files need migration
- If a shot is half done, finish it with 0.1.1

## Related projects

- [MMDKit](https://github.com/amamegurine/MMDKit): a toolkit for making MMD videos in Unreal Engine 5.8. It records the hair and skirts from the Miyura node, checks them, and bakes them to an animation

## License

| | License |
|---|---|
| Solver, Unreal plugin, tests and tools | MPL-2.0 |
| Headers, schemas, examples and presets | MIT |
| Blender add-on | GPL-3.0-or-later |
| Documentation | CC-BY-4.0 |
| Pictures in `assets/` | All rights reserved |

See [COPYRIGHT.md](COPYRIGHT.md) for details.
