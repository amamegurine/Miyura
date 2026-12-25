# Copyright and licensing / 版权与许可

Copyright (c) 2026 amamegurine

## Licenses by directory / 目录许可

| Files / 文件 | License / 许可证 |
|---|---|
| `src/`, `rig/src/`, `rig/bench/`, `rig/tools/`, `tests/`, `tools/`, `CMakeLists.txt` | MPL-2.0 |
| `include/miyura/`, `rig/include/miyura_rig/`, `schemas/`, `examples/`, `rig/presets/` | MIT |
| `rig/src/casefold_cs_table.inc` | MPL-2.0 AND Unicode-3.0 |
| `hosts/blender/` | GPL-3.0-or-later |
| `hosts/ue5/` | MPL-2.0 |
| `README.md`, `README.zh-CN.md`, `README.ja.md`, `COPYRIGHT.md`, `hosts/*/README.md` | CC-BY-4.0 |
| `assets/` | All rights reserved / 保留所有权利 |

Source files carry SPDX headers (`SPDX-FileCopyrightText`, `SPDX-License-Identifier`). Files that cannot hold comments, such as presets, examples and test data, are declared in `REUSE.toml`. The license texts are in `LICENSES/`: `MIT.txt`, `MPL-2.0.txt`, `GPL-3.0-or-later.txt`, `CC-BY-4.0.txt` and `Unicode-3.0.txt`, one for each license named in the table. The notice for `assets/` is `LicenseRef-All-Rights-Reserved.txt`.

The demo animation in `assets/` shows the character Soyogi-Chan, © amamegurine. The animation, the character and her model are not covered by the open licenses above, and the model is not part of this repository.

MPL-2.0 applies per file. If you distribute a modified version of an MPL-2.0 file, that file must remain under MPL-2.0. Linking the compiled libraries into a larger work does not put the rest of that work under MPL-2.0. When distributing binaries, MPL-2.0 section 3.2 requires telling recipients how to obtain the corresponding source. The MPL-2.0 files are not marked "Incompatible With Secondary Licenses", so they stay compatible with the GPL.

The headers, schema, examples and presets are MIT so that other tools can read and write `.miyura` files and use the C ABI without restriction.

`rig/src/casefold_cs_table.inc` is generated from the Unicode 15.1.0 `CaseFolding.txt` and is also covered by the Unicode License.

The Blender add-on in `hosts/blender/` is GPL-3.0-or-later, as Blender add-ons are. Its package bundles `miyura.dll` and the preset JSON, which keep their own licenses (MPL-2.0 and MIT); MPL-2.0 section 3.3 allows distributing them together with GPL code.

---

源文件头部带有 SPDX 标识（`SPDX-FileCopyrightText` 与 `SPDX-License-Identifier`）。无法写注释的文件，如预设、示例和测试数据，由 `REUSE.toml` 统一声明。许可证原文在 `LICENSES/`：`MIT.txt`、`MPL-2.0.txt`、`GPL-3.0-or-later.txt`、`CC-BY-4.0.txt`、`Unicode-3.0.txt`，与上表出现的许可一一对应；`assets/` 的声明是 `LicenseRef-All-Rights-Reserved.txt`。

`assets/` 里的演示动图出现的角色是 Soyogi-Chan，© amamegurine。动图、角色和她的模型都不适用上面的开源许可，模型也不在本仓库里。

MPL-2.0 按文件生效：分发修改过的 MPL-2.0 文件时，该文件仍须以 MPL-2.0 发布；把编译好的库链接进更大的作品，不会让作品的其余部分受 MPL-2.0 约束。分发二进制时，按 MPL-2.0 第 3.2 条须告知接收方如何取得对应源码。这些 MPL-2.0 文件没有标注 “Incompatible With Secondary Licenses”，因此与 GPL 兼容。

头文件、schema、示例和预设采用 MIT，方便其他工具不受限制地读写 `.miyura` 文件、调用 C ABI。

`rig/src/casefold_cs_table.inc` 由 Unicode 15.1.0 的 `CaseFolding.txt` 生成，同时适用 Unicode 许可。

`hosts/blender/` 下的 Blender 扩展按 Blender 扩展的惯例采用 GPL-3.0-or-later。扩展包里随附的 `miyura.dll` 和预设 JSON 保留各自的许可（MPL-2.0 和 MIT）；按 MPL-2.0 第 3.3 条，可以与 GPL 代码一起分发。
