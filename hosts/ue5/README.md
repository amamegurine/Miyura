# Miyura for Unreal Engine 5

`MiyuraUE` is an Unreal Engine plugin that adds a Miyura chain physics node to the AnimGraph. The plugin only moves data, draws the UI and schedules work; coordinate conversion, chain discovery and solving all happen in `miyura.dll` through its C ABI.

- Unreal Engine 5.8, Win64
- License: MPL-2.0

## Layout

```
hosts/ue5/
  MiyuraUE/
    MiyuraUE.uplugin
    Source/
      ThirdParty/MiyuraRig/   external module for miyura.lib, miyura.dll and the header (copied in by the build script)
      MiyuraRuntime/          Data Asset, AnimGraph runtime node, engine-independent glue (MiyuraRigGlue.h)
      MiyuraEditor/           AnimGraph node and the Details panel
  TestProject/                project used by the editor automation tests
```

## Build

1. Build the library: `tools\build.cmd msvc Release`.
2. Run `tools\build_ue5_plugin.cmd`. It copies the DLL, import library, header and default presets into the plugin (these copies are ignored by git), then runs `RunUAT BuildPlugin` and writes the result to `build\ue5_pkg\MiyuraUE`.
   - `tools\build_ue5_plugin.cmd stage` only copies the files.
   - The engine is expected in `C:\Program Files\Epic Games\UE_5.8`; set `UE_ROOT` to use another location.
   - Set `MIYURA_BUILD_DIR` to take the library from another CMake build directory.

## Install

- Copy `build\ue5_pkg\MiyuraUE` to your project's `Plugins\MiyuraUE`, or
- for development, run `tools\build_ue5_plugin.cmd stage` and copy or link `hosts\ue5\MiyuraUE` into `Plugins\`; the project build compiles it.

## Use

1. Create a Data Asset of class **Miyura Rig Asset**. A new asset contains the default naming rules and presets.
2. In the AnimGraph, add **Miyura Chain Physics** after the pose to simulate and set its Rig Asset.
3. Node inputs: Blend Weight (0 = animation only, 1 = physics only), Global Wind, Time Scale, Enable Wind Turbulence.

The asset's Details panel is generated from the parameter metadata in `miyura.dll`: basic parameters are shown by group, advanced ones are collapsed. Edits are stored as overrides on the asset. Parameter changes are applied without resetting the simulation when possible; changes that affect topology rebuild the session.

Other asset settings:

- **Files**: import and export presets, and import or export `.miyura` assets. A non-empty asset text switches to asset mode, which builds directly from the `.miyura` file without analysis.
- **Sources**: a Source Mesh and a Reference Animation, used to fit body colliders from the skinned mesh and to mark animated bones. They are cached in the asset; the runtime does not read meshes or animations.
- **Colliders**: mesh fitting, sphere and capsule colliders, world colliders.
- **Ground**: optional horizontal ground plane.
- **Manual**: add or remove chain roots and set per-chain overrides.

Component and actor scale must be uniform. The session is rebuilt when the scale changes; non-uniform or negative scale leaves the pose unchanged and logs a warning once.

Each animation instance owns one session. All frame buffers are allocated when the session is built, so the per-frame update does not allocate.

## Tests

- `tests/test_ue5_glue.cpp` tests the glue layer without the engine and runs in `ctest`, including bit-identical results between frame-by-frame stepping and offline baking and between the Unreal and Blender conventions.
- `tests/test_ue5_layout.py` checks the plugin layout and build script.
- `tools\ue5_run_editor_tests.cmd` runs the editor automation tests in `TestProject` with a synthetic character. It needs `UE_ROOT` and `BLENDER_EXE` (Blender generates the test FBX).

## Known limitations

- Win64 only.
- Only local rotations are written back; bone positions follow from the parent rotations and fixed bone lengths.
- Baking to an Anim Sequence and converting Physics Assets to colliders are not implemented. VRM and PMX import is only available in the Blender add-on; move such models to Unreal as `.miyura` assets.
- Analysis can differ slightly from the Blender add-on (animated-bone detection, mesh sections, leaf bones). Use `.miyura` asset mode when both hosts must match exactly.
