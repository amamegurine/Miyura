# Miyura for Unreal Engine 5

`MiyuraUE` adds a Miyura physics node to the AnimGraph for hair, ribbons and skirts. The plugin moves data, draws the UI and schedules work; coordinate conversion, chain and sheet discovery and solving happen in `miyura.dll` through its C ABI.

| Item | Value |
|---|---|
| Version | Plugin 0.1.3, Rig ABI 2.1 (core ABI 2.1) |
| Assets | Reads and writes `miyura.asset/3` (compact and full); reads `/2`; `/1` goes through migration |
| Engine | UE 5.8; tested on 5.8.3 and 5.8.4 |
| Platform | Win64 |
| License | MPL-2.0 |

## Layout

```
hosts/ue5/
  MiyuraUE/
    MiyuraUE.uplugin
    Source/
      ThirdParty/MiyuraRig/   miyura.lib, miyura.dll and the header (copied in by the build script)
      MiyuraRuntime/          Data Asset, AnimGraph runtime node, Blueprint library, engine-independent glue (MiyuraRigGlue.h)
      MiyuraEditor/           AnimGraph node and the Details panel
```

`MiyuraRigGlue.h` includes only the C++ standard library and `miyura_rig/miyura_rig.h`.

## Build

1. Build the library: `tools\build.cmd msvc Release`.
2. Run `tools\build_ue5_plugin.cmd`. It copies the DLL, import library, header and default presets into the plugin (ignored by git), then runs `RunUAT BuildPlugin` into `build\ue5_pkg\MiyuraUE`.
   - `tools\build_ue5_plugin.cmd stage` only copies the files.
   - The engine is expected in `C:\Program Files\Epic Games\UE_5.8`; set `UE_ROOT` to change it.
   - Set `MIYURA_BUILD_DIR` to take the library from another CMake build directory.

## Install

- Copy `build\ue5_pkg\MiyuraUE` to your project's `Plugins\MiyuraUE`, or
- for development, run `stage` and copy or link `hosts\ue5\MiyuraUE` into `Plugins\`; the project build compiles it.

## Use

1. Create a Data Asset of class **Miyura Rig Asset**. A new asset contains the default naming rules and presets.
2. Set the **Source Mesh** (optionally a **Reference Animation**) and press **Analyze** to see what was found.
3. In the AnimGraph, add **Miyura Chain Physics** after the pose to simulate and set its **Rig Asset**.

Node inputs:

| Input | Effect |
|---|---|
| Blend Weight | 0 is the animation only, 1 the physics only |
| Global Wind, Gust Amplitude, Gust Frequency Hz | Wind in Unreal axes, m/s |
| Time Scale, Pause | Time factor, pause |
| Reset Dynamics | Resets to the current pose on the next frame (cuts, teleports) |
| Override Linear Inertia, Linear Inertia Override | Replaces the root linear inertia scale (move cancel) |
| Warmup Now, Warmup Now Steps | Warm up immediately |
| Use Reference Translation | Off by default. Simulated bones take the reference pose's local translation instead of the animation's (turn on when a motion with baked MMD physics carries translation keys on them and they jitter); blended by Blend Weight |
| Collect Stats, Debug Draw | Per-frame statistics; debug drawing in the editor viewport |

A LOD switch does not reset the physics: the session carries on while the reference skeleton and the asset object are unchanged; a bone the current LOD does not have follows its nearest ancestor as in the reference pose.

Details categories of the Rig Asset:

| Category | Contents |
|---|---|
| Host | Bone axis, reference origin, world up |
| Feel | Soft, Settle, Float and Swing Limit for each chain preset (hair, ribbons, accessories), the same sliders as in the Blender panel; reset. Changes reach a running preview at once |
| Rules, Presets | Naming rules, presets, fabric tier, preset status |
| Manual | Topology-only recognition, chain roots to add or exclude, per-chain overrides and filters (collision layers, node exclusion) |
| Colliders | Mesh fit, collider overrides, disable by zone, disable all and restore, native bone-attached and world colliders |
| Ground | Ground switch, height, margin |
| Session | Time policy, substeps, step clamp, inertia, warm-up; reset to the library defaults |
| Extensions | X2, X5, X9, X12 modes and instance fields, reference bones, X2 links, nominal frame interval (default: the project's fixed frame rate); suggestions, back to automatic |
| Asset | Asset text (non-empty means asset mode), asset information, clear |
| Sources | Source Mesh, Reference Animation, cached animated bones |
| Files | Import presets or a `.miyura`, export presets, export a `.miyura` (full form and hex floats optional), restore defaults |
| Diagnostics | Analyze, the diagnostics table, export as text and JSON |
| Migration | 0.1.1 data found, migrate, report, original text |

Blueprint functions (`Miyura Rig Library`): `Save Rig State` and `Restore Rig State` (session snapshots), `Get Rig Diagnostics`.

## Coordinates

| Unreal | Authority space |
|---|---|
| X | X |
| Z (up) | Y (up) |
| Y | Z |
| centimetres | metres |

- The axis map has determinant −1, which turns the left-handed frame into a right-handed one; the library conjugates rotations on both sides.
- This is the same authority frame as the Blender add-on, so assets move between the two hosts. 0.1.1 used the same map.
- Component and actor scale must be uniform. The session is rebuilt when the scale changes; non-uniform or negative scale keeps the input pose and logs one warning.

## Assets (`.miyura`)

| Form | On load |
|---|---|
| Full | Runs the stored model; also carries its edit state (the compact recipe, `recipe`), optional |
| Compact | Rebuilt from the bone geometry in its recipe and checked against the three digests; needs the same built-in presets (425). An asset of an older rule version loads when it rebuilds to the same model; otherwise, or when its rules are newer, it is refused (426) |

- Both forms bind by bone name and check only bone heads and frames (refused from 1 mm by default, code 424), not tails: Unreal bones have no tails (the glue uses the first child's head), and both forms exported from Blender load.
- The FBX armature node becomes an extra root bone in Unreal; it does not affect binding.
- Import and export go through the library, with a capability report on load; `/1` assets see below.
- With asset text set, the session is built from the asset and Details edits do not reach it (asset mode is read-only); a hot update returns `WRONG_STATE` and the session is rebuilt. Turning an asset back into Details settings is not possible yet.
- A v2 asset carries its host convention; a v2 asset written by Blender uses another buffer layout and is refused (code 400). Use v3 across hosts.

## Projects from 0.1.1

- To reproduce 0.1.1 results exactly, install the archived 0.1.1 plugin (with its DLL) from the release page.
- To move to 0.1.3, the asset's **Migration > Legacy Status** lists the 0.1.1 text it holds (rules, presets, asset); press **Migrate Legacy Data**.
  - Rules and presets become schema 2.
  - A `miyura.asset/1` with an editor binding is rebuilt on the Source Mesh skeleton as a compact `miyura.asset/3`.
  - The original text stays in the Legacy fields; the report is in Migration Report.
- Migration does not promise the old trajectories, and old snapshots are not converted. Nothing is rewritten on load.

## Threads and memory

- One session per animation instance, evaluated serially by the animation system; different instances can run in parallel.
- Frame buffers and the rollback memory are allocated when the session is created; the frame loop does not allocate.

## Tests

| Test | Contents |
|---|---|
| `tests/test_ue5_glue.cpp` (`ctest`) | Without the engine: the Unreal convention, chain and sheet discovery, workflow controls, asset round trips and asset mode, two runtimes bit-identical, no allocation per frame |
| `tests/test_ue5_layout.py` (`ctest`) | Plugin layout, build script, the glue only calls the public rig header, staged copies match the originals |

## Known limitations

- Win64 only.
- Chain bones get local rotations only; their positions follow from the parent rotations and fixed bone lengths. Cloth sheet bones also get their solved local translation, except on a scaled component or below a parent bone with uneven scale.
- With Blend Weight below 1, a chain that hangs on another simulated chain (a strand branching off a strand) starts slightly out of place: the solver carries it with the parent chain's full-weight pose.
- PMX takeover and VRM import are in the Blender add-on; their results arrive through a `.miyura` asset.
- Baking to an Anim Sequence and converting Physics Assets to colliders are not implemented.
- Analysis can differ from the Blender add-on (animated-bone detection, mesh sections, leaf bones). Move a `.miyura` asset between them when both hosts must match.
- Assets bind by bone name, and Unreal's FBX import renames bones (a space becomes `-`, punctuation such as `.` or `+` becomes `_`, blanks at the ends may be dropped). When a `miyura.asset/3` asset does not find a bone under its own name, it matches a normalised name instead (those characters count as one and the same; blanks and `-` at the ends are ignored), so a PMX asset exported under the original names (`.L` / `.R`, a leading space) loads as it is. Still refused: two bones with the same normalised name (`a.b` and `a_b`), 422; a different parent or rest pose, 423 / 424; names the engine replaces entirely (reserved words become `Null`) and names converted to romaji or English, 421. Letter case must match. v2 assets still bind by the exact name.
- A state restored after a non-uniform frame (a teleport, a change of animation speed) differs very slightly from an uninterrupted run; uniform motion restores bit for bit.
- 0.1.1 asset properties that 0.1.2 removed are skipped by the engine's serialization on load; they are neither migrated nor listed in the report. After opening a 0.1.1 project, check and set these again in the new categories (Host, Manual, Colliders, Session, Extensions, Files): `TimePolicy`, `ReferenceFrameRate`, `MaxVariableStepRefFrames`, `bSampleCurvesByArcLength`, `bAutoExcludePreflightOverlaps`, `HostPreset`, `EditPreset`, `ParamOverrides`, `ChainRuleOverrides`, `CandidateMode`, `Colliders`, `MeshFitMarginMm`, `bMeshFitTapered`, `bIgnoreMasks`, `WorldColliders`, `X4Prims`, `bSkirtX2`, `bSkirtG10`, `bForceSkirtX9`, `bHingeYield`, `bSegDimless`, `bDeclareWorldUp`, `ExtensionToggles`, `InstanceParams`, `Debug`, `bAllowRestMismatch`, `SkinMeshIds`, `bExportHexF32`, `bExportNoSources`. The 0.1.1 per-chain override and collider entry fields (`RuleName`, `Shape`, `BoneA`, `BoneB`, `Radius`, `PointA`, `PointB`) are no longer read either.
