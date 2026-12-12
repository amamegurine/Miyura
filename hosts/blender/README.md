# Miyura for Blender

Blender add-on for secondary motion on hair, skirts and accessories: live preview in the viewport and offline baking to keyframes. The add-on reads and writes Blender data and draws the panel; all solving happens in `miyura.dll`.

- Blender 4.4 or later (tested on 4.5 LTS), Windows x64
- The panel is in Chinese
- License: GPL-3.0-or-later. The bundled `miyura.dll` and preset JSON keep their own licenses (MPL-2.0 and MIT).

## Build the package

From the repository root, with Visual Studio 2022 and Python 3:

```bat
tools\build.cmd msvc Release
tools\package_blender.cmd --bundle
```

The package is written to `build\dist\miyura_blender-<version>-windows-x64.zip`. Its root is the extension root: the `.py` files, `blender_manifest.toml`, `lib/miyura.dll` and `presets/`. If `MIYURA_BLENDER_EXE` points to `blender.exe`, packaging also runs `blender --command extension validate`.

## Install

1. In Blender: Edit > Preferences > Get Extensions, open the menu at the top right and choose Install from Disk, then pick the zip (or drag the zip into the Blender window).
2. Press `N` in the 3D viewport; the add-on adds a **Miyura** tab to the sidebar.

When upgrading, uninstall the old version and restart Blender before installing the new zip: the old DLL stays loaded in the running process.

## Use

1. Import the model and its animation. The parent bones of the chains (head, hips) need animation; the simulated bones should have no keyframes.
2. Select the armature and work through the panel sections in order: analyze, groups and parameters, collisions, preview, bake.

Notes:

- Uniform object scale is fine. Non-uniform scale is rejected; apply scale first.
- Models imported with mmd_tools are analyzed from their rigid bodies and joints (chains, collision groups and masks, collider shapes, node radii). Do not build the mmd_tools physics. Spring, damping and mass values are not converted.
- Models without rigid bodies (FBX, VRM, PMX without physics) get body colliders fitted from the skinned mesh. VRM spring bone colliders are read from the `.vrm` file when one is given.
- **Bake to keyframes** bakes the scene frame range; baking the same file twice with the same settings gives bit-identical keys.
- A model can be exported as a `.miyura` asset and loaded back in asset mode, which skips analysis and gives the same result in other hosts.

The DLL is looked up in this order: the `MIYURA_DLL` or `MIYURA_RIG_DLL` environment variable, `lib/miyura.dll` inside the add-on, then `build/msvc/Release/miyura.dll` in the repository. It is copied to the temp directory before loading, so the library can be rebuilt while Blender is open.

## Tests

```bat
python tests\test_blender_host.py build\msvc\Release\miyura.dll
python tests\test_blender_package.py build\msvc\Release\miyura.dll
python tools\blender_smoke.py "<path to blender.exe>" [zip or directory]
```

The first two run with a mocked `bpy` and are part of `ctest`. `blender_smoke.py` installs the package into an isolated user directory under `build\` and runs analysis, preview and baking in a real Blender on a synthetic scene. Set `MIYURA_BLENDER_EXE` before configuring CMake to register it with `ctest`.

## Known limitations

- Windows x64 only.
- The rotation mode of simulated bones is switched to quaternions.
- With the ground enabled, the ground wins over body colliders: if the animation pushes a chain root below the ground, nodes are lifted and may press into nearby body parts.
- When the animation moves a hand or leg into the root of a skirt, the skirt cannot move out of the way.

`miyura_bake.py` and `miyura_ctypes.py` are an earlier single-file script, kept for reference and no longer maintained.
