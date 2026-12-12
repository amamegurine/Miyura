English | [简体中文](README.zh-CN.md) | [日本語](README.ja.md)

# Miyura

Miyura is a deterministic solver for secondary motion on character bone chains such as hair, skirts and accessories. For the same input it produces bit-identical output, including across MSVC and clang-cl builds and after saving and restoring state.

Status: development preview. Miyura is still being developed and further releases will follow. The C ABI, the asset format and the numerical output may change between releases.

## Determinism

- Strict floating point: `/fp:precise`, no fast-math, no FMA contraction. The `no_fma_instructions` tests scan both DLLs with `dumpbin`.
- Transcendental functions are implemented in the library instead of coming from the C runtime.
- The solver does not depend on uninitialized memory, hash-table order, pointer values, clocks, random numbers or thread scheduling.
- Each instance keeps all of its state in one contiguous block. There is no global mutable state, and the library does not create threads.
- With all extensions disabled, the output matches the base behavior bit for bit.

The test suite compares against golden data in `tests/data/golden_v1/`. `tools/xplat_check.cmd` runs the same driver built with MSVC and with clang-cl, resumes each build from the other's snapshot, and compares the output hashes.

## Libraries

| Library | Header | Purpose |
|---|---|---|
| `miyura_kernel.dll` | `include/miyura/miyura.h` | The solver: model creation, single and batch stepping, state save, load and compare, time adapter |
| `miyura.dll` | `rig/include/miyura_rig/miyura_rig.h` | Integration layer on top of the kernel: host coordinate conversion, skeleton loading, chain discovery and presets, collider mapping and mesh fitting, per-frame stepping and offline baking, `.miyura` read and write |

Both libraries have a C11 ABI with opaque handles, size-prefixed structs and error codes. `miyura.dll` links the kernel statically, so a host integration ships `miyura.dll` and the preset JSON from `rig/presets/`. Use `miyura_kernel.dll` directly if you build solver models yourself. The solver works in a right-handed, +Y-up space measured in meters; when going through the rig, `miyura_rig_set_host_convention` converts from the host's conventions. Comments in the public headers are currently in Chinese.

## Host plugins

| Path | Host | License |
|---|---|---|
| [`hosts/blender/`](hosts/blender/) | Blender 4.4 or later: add-on with live viewport preview and offline baking to keyframes | GPL-3.0-or-later |
| [`hosts/ue5/`](hosts/ue5/) | Unreal Engine 5.8: AnimGraph node plugin, plus a test project | MPL-2.0 |

Both plugins are thin layers. They read and write host data and draw the UI; all solving happens in `miyura.dll`. Each directory has its own README with build and install steps.

## Building

Requirements:

- Windows x64
- Visual Studio 2022 with the C++ desktop workload (Build Tools also work); for clang-cl, the C++ Clang tools component
- CMake 3.20 or later
- Python 3 (optional, only for the scripts in `tools/` and `rig/tools/`)

`tools\build.cmd` configures, builds and runs all tests:

```bat
tools\build.cmd msvc Release
tools\build.cmd clang Release
```

Arguments: toolchain (`msvc` or `clang`, default `msvc`), configuration (`Release` or `Debug`, default `Release`), build directory (default `build\<toolchain>`). The DLLs and import libraries end up in `build\msvc\Release\` or `build\clang\`. The static libraries `miyura_static.lib` and `miyura_rig_static.lib` are built too.

`bench_rig_session` is a benchmark labeled `perf`. To run the tests without it: `ctest --test-dir build\msvc -C Release -LE perf`.

Cross-compiler check, after building with both toolchains:

```bat
tools\xplat_check.cmd build\msvc\Release build\clang build\xplat
```

## Layout

| Path | Contents |
|---|---|
| `include/miyura/` | Kernel headers |
| `src/` | Kernel implementation and math functions |
| `rig/include/miyura_rig/` | Rig header |
| `rig/src/` | Rig implementation |
| `rig/presets/` | Default presets and bone naming rules (JSON) |
| `rig/bench/` | Rig benchmark |
| `rig/tools/`, `rig/TEST_VECTORS.md` | Independent derivation of the rig test vectors |
| `schemas/` | JSON Schema for `.miyura` files |
| `examples/` | Example `.miyura` files |
| `hosts/blender/`, `hosts/ue5/` | Host plugins |
| `tests/` | Tests and golden data |
| `tools/` | Build script, FMA check, cross-compiler check, generators |

## Getting started

- API: [`include/miyura/miyura.h`](include/miyura/miyura.h) and [`rig/include/miyura_rig/miyura_rig.h`](rig/include/miyura_rig/miyura_rig.h)
- Asset format: [`schemas/miyura.asset.v1.schema.json`](schemas/miyura.asset.v1.schema.json), with [`examples/minimal.miyura`](examples/minimal.miyura) as a one-chain example. The schema covers structure only; value ranges are checked when the asset is loaded.
- Usage examples: `tests/rig_synth.h` runs the modeling steps through the public rig header, and `tests/test_rig_abi_c.c` calls the rig from plain C (context, rules, presets)

A typical rig integration calls, in order:

```c
miyura_rig_create
miyura_rig_load_rules / miyura_rig_load_presets   /* JSON from rig/presets/ */
miyura_rig_set_host_convention
miyura_rig_load_skeleton
miyura_rig_set_candidates                         /* optionally after miyura_rig_suggest_candidates */
miyura_rig_discover_chains
miyura_rig_group_chains
miyura_rig_set_collider_prims                     /* optional, with the next two */
miyura_rig_select_colliders
miyura_rig_run_preflight
miyura_rig_build_model
miyura_rig_session_create
miyura_rig_session_step_online                    /* per frame, or miyura_rig_session_bake_offline for a clip */
```

Calling an earlier modeling step again invalidates the results of the later ones.

## License

| Files | License |
|---|---|
| `src/`, `rig/src/`, `rig/bench/`, `rig/tools/`, `tests/`, `tools/`, `CMakeLists.txt` | MPL-2.0 |
| `include/miyura/`, `rig/include/miyura_rig/`, `schemas/`, `examples/`, `rig/presets/` | MIT |
| `rig/src/casefold_cs_table.inc` | MPL-2.0 AND Unicode-3.0 |
| `hosts/blender/` | GPL-3.0-or-later |
| `hosts/ue5/` | MPL-2.0 |
| `README*.md`, `COPYRIGHT.md` | CC-BY-4.0 |

Source files carry SPDX headers, and `REUSE.toml` covers the rest. See [COPYRIGHT.md](COPYRIGHT.md) and [LICENSES/](LICENSES/).
