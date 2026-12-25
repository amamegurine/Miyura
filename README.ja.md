[English](README.md) | [简体中文](README.zh-CN.md) | 日本語

# Miyura

3D キャラクターの髪やスカートを揺らす物理エンジンです。Blender アドオンと Unreal Engine 5 プラグインがあり、C ライブラリとしても使えます。

> [!NOTE]
> 開発中です。API、ファイル形式、揺れ方はバージョンによって変わることがあります。大きな動きではまだ貫通します。

![Soyogi-Chan が走ってきて止まり、一回転する。髪とスカートが一緒に揺れる](assets/miyura_demo.gif)

キャラクター：Soyogi-Chan © amamegurine（モデルはリポジトリに含まれません）

## 機能

- 髪、リボン、アクセサリー、スカート、マントに対応
- スケルトンから髪とスカートを探し、体のコライダーも自動で作成（間違いは手動で直せます）
- スカートとマントは布として計算。シルク、綿麻、デニム、レザーから選べます
- PMX、VRM、FBX のモデルに対応
- 風と地面との衝突
- Blender でのリアルタイムプレビューと、キーフレームへのベイク
- 入力が同じなら、結果は毎回まったく同じ

i7-12700K では、多くのモデルが 1 フレーム 1 ミリ秒未満、一番重いモデルで 8 ミリ秒ほどです。

## 動作環境

- Windows x64
- Blender 4.5 以降（4.5.5 と 5.3.1 で確認）。パネルは中国語のみです
- Unreal Engine 5.8

MikuMikuDance にはまだ対応していません（対応予定）。PMX モデルは Blender に読み込めば使えます。

## Blender

1. [Releases](https://github.com/amamegurine/Miyura/releases) から `miyura_blender-0.1.2-windows-x64.zip` をダウンロードし、Blender の「プリファレンス > エクステンションを入手」で「ディスクからインストール」を選ぶ。旧バージョンがある場合は、先に削除して Blender を再起動
2. モーション付きのモデルを読み込み、アーマチュアを選択して `N` キーで Miyura パネルを開く
3. `分析骨架`（解析）、`实时预览`（プレビュー）の順にクリック
4. よければ `烘焙动画`（ベイク）をクリック

mmd_tools で読み込んだモデルでは、mmd_tools の物理演算はビルドしないでください。

設定の説明と 0.1.1 からの移行は [hosts/blender](hosts/blender/README.md) を見てください。

## Unreal Engine 5

プラグインは自分でビルドする必要があります。必要なツールは[ビルドとテスト](#ビルドとテスト)を見てください。

```bat
tools\build.cmd msvc Release
tools\build_ue5_plugin.cmd
```

1. `build\ue5_pkg\MiyuraUE` をプロジェクトの `Plugins` フォルダーにコピー
2. Miyura Rig Asset を作成し、Source Mesh を設定して Analyze を押す
3. アニメーションブループリントに Miyura Chain Physics ノードを追加し、作成したアセットを指定

詳しくは [hosts/ue5](hosts/ue5/README.md) を見てください。

## C API

自分のプログラムに組み込むときは、`miyura.dll` と `rig/presets/` のプリセットを使います。ヘッダーは [miyura_rig.h](rig/include/miyura_rig/miyura_rig.h) です。呼び出しの流れはだいたい次のとおりです。

```c
miyura_rig_create
miyura_rig_load_rules / miyura_rig_load_presets   /* rig/presets/ の JSON */
miyura_rig_set_host_convention                    /* 座標軸、単位、行列の順序 */
miyura_rig_load_skeleton
miyura_rig_set_world_up
miyura_rig_set_skin                               /* 任意。メッシュから体のコライダーを作る */
miyura_rig_discover_chains
miyura_rig_build_model
miyura_rig_session_config_default
miyura_rig_session_create
miyura_rig_session_step_online                    /* 毎フレーム呼ぶ */
```

C のサンプルは [test_rig_abi_c.c](tests/test_rig_abi_c.c) にあります。ソルバーだけを使う場合は [miyura.h](include/miyura/miyura.h) を見てください。

## ビルドとテスト

Visual Studio 2022（C++ デスクトップ開発）、CMake 3.20 以降、Python 3 が必要です。

`tools\build.cmd` はビルドしたあとテストも実行します。最初の引数は `msvc` か `clang` です。Blender 関連のテストには NumPy が必要です。Blender アドオンを自分でパッケージするときは、続けて `tools\package_blender.cmd` を実行します。zip は `build\dist` にできます。

## 0.1.2 の変更点

- 髪を一本の束ごとまとめて計算するように変更
- スカートとマントを布として計算するように変更
- 体が止まると、髪とスカートも落ち着くように改善
- ファイル形式が `miyura.asset/3` に。v2 はそのまま使えます。v1 は移行が必要です

## 既知の問題

- ハイキック、深いランジ、しゃがみで、スカートが脚に挟まったり膝が出たりすることがある
- 深いランジで、膝のあたりが伸びるスカートがある
- 髪がとても多いモデルでは、急に止まったあとしばらく震えることがある
- 初期設定では、髪がやや垂れ気味で、揺れも少し大きい
- Unreal で Blend Weight を 1 未満にすると、枝分かれした髪が少しずれる

## ライセンス

ソースコードは MPL-2.0、ヘッダー・スキーマ・サンプル・プリセットは MIT、Blender アドオンは GPL-3.0-or-later、ドキュメントは CC-BY-4.0 です。デモの GIF は無断転載禁止です。詳しくは [COPYRIGHT.md](COPYRIGHT.md) を見てください。
