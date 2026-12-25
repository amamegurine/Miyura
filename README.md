English | [简体中文](README.zh-CN.md) | [日本語](README.ja.md)

# Miyura

Hair and skirt physics for 3D characters. Comes with a Blender add-on and an Unreal Engine 5 plugin, and can be used as a C library.

> [!NOTE]
> Still in development. The API, file format and results may change between versions, and big movements can still clip.

![Soyogi-Chan runs up, stops and turns around, hair and skirt moving along](assets/miyura_demo.gif)

Character: Soyogi-Chan © amamegurine (the model is not in this repository)

## Features

- Hair, ribbons, accessories, skirts and capes
- Finds hair and skirts in the skeleton and creates body colliders. You can fix what it gets wrong
- Skirts and capes are simulated as cloth: silk, cotton, denim or leather
- Works with PMX, VRM and FBX models
- Wind and ground collision
- Live preview in Blender, or bake to keyframes
- Same input, exactly the same result every time

On an i7-12700K most models take less than 1 ms per frame, the heaviest about 8 ms.

## Requirements

- Windows x64
- Blender 4.5 or later, tested on 4.5.5 and 5.3.1. The panel is in Chinese only
- Unreal Engine 5.8

MikuMikuDance is not supported yet, but planned. For now you can import PMX models into Blender.

## Blender

1. Download `miyura_blender-0.1.2-windows-x64.zip` from [Releases](https://github.com/amamegurine/Miyura/releases). In Blender, go to `Preferences > Get Extensions` and choose `Install from Disk`. If you have an older version, remove it and restart Blender first
2. Import a model with animation, select the armature and press `N` to open the Miyura panel
3. Click `分析骨架` (analyze), then `实时预览` (live preview)
4. When it looks right, click `烘焙动画` (bake)

If you import with mmd_tools, don't build its physics.

See [hosts/blender](hosts/blender/README.md) for the settings and for moving projects from 0.1.1.

## Unreal Engine 5

The plugin has to be built from source. See [Building and testing](#building-and-testing) for the tools you need.

```bat
tools\build.cmd msvc Release
tools\build_ue5_plugin.cmd
```

1. Copy `build\ue5_pkg\MiyuraUE` to the `Plugins` folder of your project
2. Create a Miyura Rig Asset, set its Source Mesh and press Analyze
3. Add a Miyura Chain Physics node to your Animation Blueprint and pick the asset

See [hosts/ue5](hosts/ue5/README.md) for details.

## C API

To use it in your own program you need `miyura.dll` and the presets in `rig/presets/`. The header is [miyura_rig.h](rig/include/miyura_rig/miyura_rig.h). The calls go roughly like this:

```c
miyura_rig_create
miyura_rig_load_rules / miyura_rig_load_presets   /* JSON from rig/presets/ */
miyura_rig_set_host_convention                    /* axes, units, matrix order */
miyura_rig_load_skeleton
miyura_rig_set_world_up
miyura_rig_set_skin                               /* optional, makes body colliders from the mesh */
miyura_rig_discover_chains
miyura_rig_build_model
miyura_rig_session_config_default
miyura_rig_session_create
miyura_rig_session_step_online                    /* once per frame */
```

[test_rig_abi_c.c](tests/test_rig_abi_c.c) is an example in plain C. If you only want the solver, see [miyura.h](include/miyura/miyura.h).

## Building and testing

You need Visual Studio 2022 with the C++ desktop workload, CMake 3.20 or later and Python 3.

`tools\build.cmd` builds everything and runs the tests. The first argument is `msvc` or `clang`. The Blender tests need NumPy. To package the Blender add-on yourself, run `tools\package_blender.cmd` afterwards. The zip ends up in `build\dist`.

## Changes in 0.1.2

- Hair strands are solved as a whole
- Skirts and capes use a cloth solver
- Hair and skirts settle when the body stops
- New file format `miyura.asset/3`. v2 files still work, v1 files need migration

## Known issues

- In high kicks, deep lunges and full squats a skirt can get stuck between the legs or show the knees
- Some skirts stretch near the knee in deep lunges
- Very dense hair can shake for a moment after a sudden stop
- With the default settings hair hangs a bit low and swings a bit wide
- In Unreal, branching strands are slightly off when Blend Weight is below 1

## License

The source is MPL-2.0. Headers, schemas, examples and presets are MIT, the Blender add-on is GPL-3.0-or-later and the documentation is CC-BY-4.0. The demo GIF is all rights reserved. See [COPYRIGHT.md](COPYRIGHT.md).
