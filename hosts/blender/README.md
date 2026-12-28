# Miyura for Blender

Blender add-on for secondary motion on hair, ribbons, skirts and accessories: live preview in the viewport and offline baking to keyframes. The add-on reads and writes Blender data in bulk and draws the panel; all solving happens in `miyura.dll`.

| Item | Value |
|---|---|
| Version | Add-on 0.1.3, Rig ABI 2.1 (core ABI 2.1) |
| Assets | Writes `miyura.asset/3` (compact by default, full on request); reads `/3` and `/2`; `/1` goes through migration |
| Platform | Windows x64, `lib/miyura.dll` bundled |
| Blender | Minimum 4.5.0; 0.1.3 is tested on 4.5.5 LTS, 5.3.1 was last tested with 0.1.2 |
| Panel language | Chinese |
| License | GPL-3.0-or-later; the bundled `miyura.dll` is MPL-2.0, the preset JSON MIT |

## Build the package

From the repository root, with Visual Studio 2022 and Python 3:

```bat
tools\build.cmd msvc Release
tools\package_blender.cmd
```

- Output: `build\dist\miyura_blender-0.1.3-windows-x64.zip`. Its root is the extension root.
- Contents: the `.py` files, `blender_manifest.toml`, `NOTICE.txt`, `lib/miyura.dll` and `presets/`.
- Size: the package sources (without the DLL) stay under 1024 KB; a test checks it.
- With `MIYURA_BLENDER_EXE` set, packaging also runs `blender --command extension validate`.

## Install and upgrade

1. Edit > Preferences > Get Extensions, open the menu at the top right, choose Install from Disk and pick the zip (or drag the zip into Blender).
2. Press `N` in the 3D viewport; the add-on adds a **Miyura** tab to the sidebar.
3. To upgrade: uninstall the old version, restart Blender, then install the new zip. The old DLL stays loaded until Blender restarts.

Floating-point environment: the library computes only with round-to-nearest and FTZ / DAZ off. Blender 5.3 runs Python with FTZ / DAZ on, so the add-on switches to the default environment for each library call and restores Blender's control word afterwards.

DLL lookup order: `MIYURA_RIG_DLL` or `MIYURA_DLL`, then `lib/miyura.dll` in the add-on, then `build/msvc/Release/miyura.dll` in the repository. The DLL is copied to the temp directory before loading, so it can be rebuilt while Blender is open.

## Use

1. Import the model and its animation. The parents of the chains (head, hips) need animation; the simulated bones should have no keyframes.
2. Uniform object scale is fine; apply non-uniform scale first.
3. Select the armature and use **Analyze**, **Live preview** and **Bake** in the Miyura panel.
4. Bake writes quaternion keys over the scene frame range; two bakes of the same file with the same settings are bit-identical. **Clear bake** removes the written curves.

For mmd_tools models, do not build the mmd_tools physics; analyze directly.

## Panel

Two layers that edit one preset document:

| Mode | Shows |
|---|---|
| Simple (default) | Groups, four semantic sliders, fabric tier, key warnings and solver status, ground and wind, bake |
| Pro | All SI parameters, the collider table, recognition, session and workflow, native colliders, extensions, diagnostics, preset files |

Main sections:

| Section | Contents |
|---|---|
| Status bar | Analysis or asset mode, chains in the live preview, bake present, timeline warning with a one-click switch to every-frame playback, failure reason |
| Analysis result | Chains, sheets, colliders, skipped chains; recognition method and collider sources; warnings such as initial penetration or no collider left after filtering |
| Groups | Group switch and preset; override one group (a copy named `<preset>@<root>`) or follow the shared preset |
| Body colliders (pro) | Per collider: enabled, radius, margin; disable all, disable by zone, restore all |
| Recognition (pro) | Topology-only recognition, mesh fit, chain roots to add or exclude, per-chain collision layers and node exclusion |
| Session and workflow | Time policy, substeps, linear and angular inertia, warm-up, cut frames; pause, warm up now, move-cancel override, save and restore the preview state, statistics |
| Native colliders (pro) | Bone-attached and world collider objects, PMX rigid bodies, VRM spring bones and colliders, collider source mode |
| Extensions (pro) | X2, X5, X9, X12: requested and effective mode, automatic configuration, X2 links, reference bones, nominal frame interval, back to automatic |
| Ground and wind | Ground plane, wind and gusts |
| Bake and asset | Bake, clear bake, export `.miyura`, use a `.miyura` asset |
| Diagnostics | Per-chain requested and effective state, fallback reasons, warnings, sources, extension statistics; export as text and JSON |
| Debug overlay | Zone colliders, push-out arrows, the sheet mesh, X2 links, X9 group pairs, X12 proxy points; no diagnostic calls while off |

## Assets (`.miyura`)

| Form | Use | On load |
|---|---|---|
| Compact (default) | Everyday saving, small | Rebuilt from the bone geometry in its recipe and checked against the three digests. Needs the same built-in presets (425). An asset of an older rule version loads when it rebuilds to the same model; otherwise, or when its rules are newer, it is refused (426) |
| Full | Long-term delivery, independent of the rule version | Runs the stored model. Also carries its edit state (the compact recipe, `recipe`), optional |

- Export from Bake and asset > Export `.miyura`, with the options Full form and Hex floats. With an asset in use, export writes that asset (the full form byte for byte) instead of a new analysis.
- With an asset in use the session is built from it and panel edits do not reach the session (asset mode is read-only). Turning a loaded asset back into panel settings is not possible yet.
- Load by ticking Use `.miyura` asset. A capability report comes first; `/3` and `/2` load directly, `/1` see below.
- PMX and VRM takeover results travel with the asset; other hosts do not read the source files.
- Both forms bind to the current skeleton by bone name and check only bone heads and frames (refused from 1 mm by default, code 424), not tails, so both forms load in Unreal Engine.
- Extra bones above the asset's root (such as the FBX armature node) do not affect binding; a compact export from such a skeleton includes that bone.
- A v2 asset carries its host convention. A v2 asset written by another host (Unreal Engine) uses another buffer layout and is refused (code 400); use v3 across hosts.

## Model sources

- **PMX**: tick PMX rigid body takeover. Chains follow the joints, lateral joints become X2 links. By default static rigid bodies only anchor the chains and the body colliders are fitted from the mesh; without a mesh to fit, or with the source set to Mixed or Native only, they become colliders with their PMX groups and masks. Spring, damping and mass values are not converted.
- **VRM**: tick Read VRM spring bones and pick the `.vrm` (0.x and 1.0). Spring bone roots join the chains; VRM colliders are optional.
- **No rigid bodies** (FBX and others): body colliders are fitted from the skinned mesh in four zones.

## Projects from 0.1.1

- To reproduce 0.1.1 results exactly, install the archived 0.1.1 add-on (with its DLL) from the release page.
- To move to 0.1.3, open the file; the panel reports 0.1.1 data. Click **Migrate 0.1.1 data**.
  - Version 1 presets become schema 2. Reference bones, X2 links, collision filters and world up from the advanced text block become panel declarations; settings that cannot be kept are listed.
  - A version 1 `.miyura` with an editor binding is rebuilt on the current skeleton and written as `*_v3.miyura`; the original is left as it is.
  - The original text stays in the scene; the report goes to Diagnostics.
- Migration does not promise the old trajectories, and old snapshots are not converted. Nothing is converted on open.

## Tests

```bat
python tests\test_blender_host.py build\msvc\Release\miyura.dll
python tests\test_blender_012.py build\msvc\Release\miyura.dll
python tests\test_blender_package.py build\msvc\Release\miyura.dll
python tools\blender_smoke.py "<path to blender.exe>" [zip or directory]
```

- `tests/test_blender_*.py` run with a mocked `bpy`, are part of `ctest` and need NumPy.
- `tools/blender_smoke.py` installs the package into an isolated user directory and runs a synthetic character in a real Blender: analysis, both panel layers, group overrides, the collider table, bake and clear, preview (statistics, warm-up, state save and restore, pause), diagnostics, a v3 asset round trip and the debug overlay, then save and reopen, an action switch, disable and enable, and a script reload, each followed by a bit-identical bake.
- Set `MIYURA_BLENDER_EXE` before configuring CMake to register the smoke test with `ctest`.

| Blender | Status |
|---|---|
| 4.5.5 LTS | Smoke test passes; cross-host check with Unreal Engine 5.8.3 passes |
| 5.3.1 (with 0.1.2) | Smoke test passes; its side of the cross-host check is bit-identical to 4.5.5 |
| 4.4.x and older | Not supported (manifest minimum 4.5.0) |

## Known limitations

- Windows x64 only.
- The rotation mode of simulated bones is switched to quaternions.
- Undo is checked by hand only; the smoke test runs without a window.
- When a chain hangs off another chain's bone (common in PMX mode), the live preview reads the pose the previous preview frame wrote. Baking is not affected: it samples previously baked bones from the original animation, so repeated bakes are bit-identical.
- With the ground on, the ground wins over body colliders: if the animation pushes a skirt root below the ground, the skirt is lifted into the thighs. Align the ground or adjust the animation.
- When the animation moves a hand or leg into a skirt root, the root stays on the hips and the skirt cannot move out of the way.
- Analysis can differ between hosts (animated-bone detection, mesh sections, leaf bone tails). Move a `.miyura` asset between them when both hosts must match.
- A state restored after a non-uniform frame (a teleport, a change of animation speed) differs very slightly from an uninterrupted run; uniform motion restores bit for bit.
