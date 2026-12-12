[English](README.md) | [简体中文](README.zh-CN.md) | 日本語

# Miyura

Miyura は、髪、スカート、アクセサリーなどのボーンチェーンを対象にした、キャラクター二次運動の決定論的ソルバーです。同じ入力に対してビット単位で同じ出力を返します。MSVC ビルドと clang-cl ビルドの間でも、状態を保存して復元したあとでも一致します。

ステータス：開発プレビュー。開発は継続中で、今後もリリースを予定しています。C ABI、アセット形式、数値出力はリリース間で変わることがあります。

## 決定性

- 厳密な浮動小数点：`/fp:precise`、fast-math なし、FMA への縮約なし。`no_fma_instructions` テストが `dumpbin` で両方の DLL を検査します。
- 超越関数は C ランタイムのものを使わず、ライブラリ内で実装しています。
- ソルバーは未初期化メモリ、ハッシュテーブルの順序、ポインタ値、時計、乱数、スレッドのスケジューリングに依存しません。
- インスタンスの状態はすべて一つの連続したメモリブロックにあります。グローバルな可変状態はなく、ライブラリはスレッドを作りません。
- 拡張をすべて無効にすると、出力は基本動作とビット単位で一致します。

テストスイートは `tests/data/golden_v1/` のゴールデンデータと照合します。`tools/xplat_check.cmd` は同じドライバを MSVC と clang-cl でビルドして実行し、互いのスナップショットから再開させたうえで出力ハッシュを比較します。

## ライブラリ

| ライブラリ | ヘッダー | 役割 |
|---|---|---|
| `miyura_kernel.dll` | `include/miyura/miyura.h` | ソルバー本体：モデル作成、単体・バッチのステップ、状態の保存・読み込み・比較、時間アダプタ |
| `miyura.dll` | `rig/include/miyura_rig/miyura_rig.h` | kernel の上の連携層：ホスト座標系の変換、スケルトン読み込み、チェーン検出とプリセット、コライダーの対応付けとメッシュフィット、フレームごとのステップとオフラインベイク、`.miyura` の読み書き |

どちらも C11 ABI で、不透明ハンドル、先頭にサイズを持つ構造体、エラーコードを使います。`miyura.dll` は kernel を静的にリンクしているので、ホスト連携では `miyura.dll` と `rig/presets/` のプリセット JSON を同梱すれば足ります。ソルバーのモデルを自前で組み立てる場合は `miyura_kernel.dll` を直接使えます。ソルバー内部の座標系は右手系、+Y が上、単位はメートルです。rig を使う場合は `miyura_rig_set_host_convention` でホスト側の規約から変換します。公開ヘッダーのコメントは現在中国語です。

## ホストプラグイン

| パス | ホスト | ライセンス |
|---|---|---|
| [`hosts/blender/`](hosts/blender/) | Blender 4.4 以降：ビューポートでのリアルタイムプレビューとキーフレームへのオフラインベイクを行うアドオン | GPL-3.0-or-later |
| [`hosts/ue5/`](hosts/ue5/) | Unreal Engine 5.8：AnimGraph ノードのプラグインとテストプロジェクト | MPL-2.0 |

どちらのプラグインも薄い層で、ホストのデータの読み書きと UI だけを担当し、計算はすべて `miyura.dll` が行います。ビルドとインストールの手順は各ディレクトリの README を参照してください。

## ビルド

必要なもの：

- Windows x64
- Visual Studio 2022 と「C++ によるデスクトップ開発」ワークロード（Build Tools でも可）。clang-cl を使う場合は C++ Clang ツールのコンポーネントも
- CMake 3.20 以降
- Python 3（任意。`tools/` と `rig/tools/` のスクリプトでのみ使用）

`tools\build.cmd` で構成、ビルド、全テストの実行まで行います。

```bat
tools\build.cmd msvc Release
tools\build.cmd clang Release
```

引数はツールチェーン（`msvc` または `clang`、既定 `msvc`）、構成（`Release` または `Debug`、既定 `Release`）、ビルドディレクトリ（既定 `build\<ツールチェーン>`）です。DLL とインポートライブラリは `build\msvc\Release\` または `build\clang\` に出力されます。静的ライブラリ `miyura_static.lib` と `miyura_rig_static.lib` も生成されます。

`bench_rig_session` は `perf` ラベル付きのベンチマークです。除外してテストを実行するには `ctest --test-dir build\msvc -C Release -LE perf` とします。

両方のツールチェーンでビルドしたあと、コンパイラ間の一致を確認できます。

```bat
tools\xplat_check.cmd build\msvc\Release build\clang build\xplat
```

## ディレクトリ構成

| パス | 内容 |
|---|---|
| `include/miyura/` | kernel のヘッダー |
| `src/` | kernel の実装と数学関数 |
| `rig/include/miyura_rig/` | rig のヘッダー |
| `rig/src/` | rig の実装 |
| `rig/presets/` | 既定のプリセットとボーン命名規則（JSON） |
| `rig/bench/` | rig のベンチマーク |
| `rig/tools/`、`rig/TEST_VECTORS.md` | rig テストベクターの独立した導出 |
| `schemas/` | `.miyura` の JSON Schema |
| `examples/` | `.miyura` のサンプル |
| `hosts/blender/`、`hosts/ue5/` | ホストプラグイン |
| `tests/` | テストとゴールデンデータ |
| `tools/` | ビルドスクリプト、FMA チェック、コンパイラ間チェック、生成スクリプト |

## はじめに

- API：[`include/miyura/miyura.h`](include/miyura/miyura.h)、[`rig/include/miyura_rig/miyura_rig.h`](rig/include/miyura_rig/miyura_rig.h)
- アセット形式：[`schemas/miyura.asset.v1.schema.json`](schemas/miyura.asset.v1.schema.json)。チェーン一本のサンプルは [`examples/minimal.miyura`](examples/minimal.miyura)。schema が扱うのは構造だけで、値の範囲は読み込み時に検査されます。
- 使用例：`tests/rig_synth.h` は公開ヘッダー経由でモデリング手順を一通り実行し、`tests/test_rig_abi_c.c` は rig を素の C から呼び出します（コンテキスト、ルール、プリセット）

rig でホストと連携する場合、通常は次の順に呼び出します。

```c
miyura_rig_create
miyura_rig_load_rules / miyura_rig_load_presets   /* rig/presets/ の JSON を読み込む */
miyura_rig_set_host_convention
miyura_rig_load_skeleton
miyura_rig_set_candidates                         /* 先に miyura_rig_suggest_candidates を呼んでもよい */
miyura_rig_discover_chains
miyura_rig_group_chains
miyura_rig_set_collider_prims                     /* 任意。次の二つと組で使う */
miyura_rig_select_colliders
miyura_rig_run_preflight
miyura_rig_build_model
miyura_rig_session_create
miyura_rig_session_step_online                    /* 毎フレーム。クリップ全体は miyura_rig_session_bake_offline */
```

前のモデリング手順を呼び直すと、それ以降の手順の結果は無効になります。

## ライセンス

| ファイル | ライセンス |
|---|---|
| `src/`、`rig/src/`、`rig/bench/`、`rig/tools/`、`tests/`、`tools/`、`CMakeLists.txt` | MPL-2.0 |
| `include/miyura/`、`rig/include/miyura_rig/`、`schemas/`、`examples/`、`rig/presets/` | MIT |
| `rig/src/casefold_cs_table.inc` | MPL-2.0 AND Unicode-3.0 |
| `hosts/blender/` | GPL-3.0-or-later |
| `hosts/ue5/` | MPL-2.0 |
| `README*.md`、`COPYRIGHT.md` | CC-BY-4.0 |

ソースファイルの先頭に SPDX 識別子があり、それ以外のファイルは `REUSE.toml` で宣言しています。詳しくは [COPYRIGHT.md](COPYRIGHT.md) と [LICENSES/](LICENSES/) を参照してください。
