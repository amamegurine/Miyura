[English](README.md) | [简体中文](README.zh-CN.md) | 日本語

# Miyura

Miyura は、3D キャラクターの髪、スカート、リボン、マント、アクセサリーを揺らす物理ソルバーです。

本体は特定のソフトに依存しない C ライブラリで、自分のエンジンやツールに組み込めます。Blender と Unreal Engine 5 用のプラグインも付いています。Blender では、モーション付きのモデルを読み込んで解析ボタンを押し、再生しながら揺れ方を確認して、気に入ったらキーフレームにベイクします。Unreal ではアニメーションブループリントのノードとして使います。

> [!NOTE]
> 開発中です。API、ファイル形式、揺れ方はバージョンによって変わることがあります。大きな動きではまだ貫通します。[既知の問題](#既知の問題)も見てください。

| ![Soyogi-Chan が手を後ろに組んで体を左右にひねり、ツインテールとスカートが揺れる](assets/miyura_demo.gif) | ![同じ動きに、骨格とコライダーを重ねたもの](assets/miyura_demo_bones.gif) |
|---|---|
| 髪とスカートは Miyura が計算 | 白は体の骨格、黄色は髪、ピンクはスカート、青はコライダー |

髪とスカートのパラメータは調整済みで、初期設定の動きではありません。右の図では、前髪のボーンと、頭・首・手のコライダーを省いています。

キャラクター：Soyogi-Chan © amamegurine（モデルはリポジトリに含まれません）

[**デモページ**](https://utautai.org/miyura/ja/)：真ん中の線を動かして、Miyura あり・なしを比べられます

- [特徴](#特徴)
- [動作環境](#動作環境)
- [既知の問題](#既知の問題)
- [Blender での使い方](#blender-での使い方)
- [Unreal Engine 5 での使い方](#unreal-engine-5-での使い方)
- [C API](#c-api)
- [ビルド](#ビルド)
- [0.1.2 からの移行](#012-からの移行)
- [0.1.1 からの移行](#011-からの移行)
- [関連プロジェクト](#関連プロジェクト)
- [ライセンス](#ライセンス)

## 特徴

- 剛体やジョイントを自分で用意する必要はありません。体のコライダーはメッシュから作り、髪とスカートはボーン名とスケルトンの構造から探します。日本語、中国語、英語のボーン名に対応しています
- スカートとマントは布として計算します。隣り合うボーンの列がつながっていて、風もはらみます。生地はシルク、綿麻、デニム、レザーから選べます
- 髪は一本の束をまとめて計算するので、根元の動きが毛先まで伝わります
- 風と地面との衝突に対応しています
- 同じプロジェクトなら、何度ベイクしても結果はまったく同じです。ベイクし直してもカットの見た目が変わりません

i7-12700K では、多くのモデルが 1 フレーム 1 ミリ秒未満、一番重いモデルで 8 ミリ秒ほど、まれに 16 ミリ秒かかるフレームもあります。物理計算だけの時間で、レンダリングは含みません。

## 動作環境

| | バージョン | |
|---|---|---|
| OS | Windows x64 | |
| Blender | 4.5 以降 | 0.1.3 は 4.5.5 で確認。5.3.1 は 0.1.2 での確認です。パネルは中国語のみ |
| Unreal Engine | 5.8 | 5.8.3 と 5.8.4 で確認。プラグインは自分でビルドが必要 |
| その他のエンジンやツール | | [C API](#c-api) で組み込む |

PMX、VRM（0.x と 1.0）、FBX のモデルを使えます。Blender でアーマチュアとスキンが付いていれば大丈夫です。

MikuMikuDance にはまだ対応していません（対応予定）。PMX モデルは Blender に読み込めば使えます。

## 既知の問題

- ハイキック、深いランジ、しゃがみで、スカートが脚に挟まったり膝が出たりすることがある
- 深いランジで、膝のあたりが伸びるスカートがある
- ボーンの列が少ない短いスカートでは、足を大きく開くと、列と列の間から太ももが出ることがある
- ふんわり広がったスカートは、初期設定だと垂れてしまう。プロモードで「布条」プリセットを選び、「重力缩放」を下げてください
- 急に座ると、スカートの前側がお腹にめり込む
- 地面を引きずる髪やスカートの摩擦が、設定値の約 2 倍になる
- 床に垂れた長い髪の中を脚が横切ると、髪がまれに跳ね飛ぶ
- 髪がとても多いモデルでは、急に止まったあとしばらく震えることがある
- しゃがんだまま止まっていると、髪やアクセサリーが震えたり、スカートが少しずつ上がったりするモデルがある
- 初期設定では、髪がやや垂れ気味で、揺れも少し大きい。垂れすぎるときは「飘逸」を上げ、揺れすぎるときは「甩动幅度上限」を下げてください
- Unreal で Blend Weight を 1 未満にすると、枝分かれした髪が少しずれる

## Blender での使い方

### インストール

[Releases](https://github.com/amamegurine/Miyura/releases) から `miyura_blender-0.1.3-windows-x64.zip` をダウンロードし、「編集 > プリファレンス > エクステンションを入手」を開いて、右上のメニューから「ディスクからインストール」を選びます。

旧バージョンが入っている場合は、先に削除して Blender を再起動してから、新しいものを入れてください。

### 基本の流れ

![Blender の Miyura パネル](assets/blender_panel.png)

1. モデルとモーションを読み込み、アーマチュアを選択して、3D ビューポートで `N` キーを押し、Miyura タブを開く
2. 「分析骨架」（解析）を押す。見つかった髪とスカートが「物理分组」（グループ）に並ぶ
3. 「实时预览」（プレビュー）を押して再生する。コマ落ちの警告が出たら、横のボタンで全フレーム再生に切り替える。物理計算には全フレームが必要です
4. 「物理手感」で揺れ方を調整する
5. 「烘焙动画」（ベイク）を押す。シーンのフレーム範囲にキーフレームが書き込まれる。「清除烘焙」で元に戻せます

髪とスカートのボーンにはキーフレームを付けず、頭や腰など体のボーンだけを動かしてください。均等でないスケールが付いている場合は、先に適用してください。

### 揺れ方の調整

髪やリボンには四つの項目があります。

| 項目 | |
|---|---|
| 硬 ↔ 软（硬い・柔らかい） | 柔らかいほどゆっくり揺れる |
| 停得干脆（止まり方） | 高いほど揺り戻しがなくなる |
| 飘逸（軽さ） | 高いほど軽く、動きに合わせて大きく揺れる |
| 甩动幅度上限（揺れ幅の上限） | 一節ごとに曲がる角度の上限 |

スカートとマントは生地を選ぶだけです。細かい設定は「专业模式」（プロモード）にあります。

同じ種類のグループは設定を共有します。一つだけ変えたいときは、先に「单独调这组」を押してください。

風と地面は「地面与风场」にあります。

### うまく認識されないとき

「专业模式」をオンにし、ポーズモードでボーンを選びます。抜けているものは「选中骨加起点」で追加し、揺らしたくないものは「排除选中骨」で外して、もう一度解析します。体と衝突させたくないグループは「参与碰撞」のチェックを外してください。

ボーン名に規則性がないモデルでは「纯拓扑识别」を試してください。スケルトンの構造とスキンウェイトだけで判断します。

### PMX と VRM

mmd_tools で PMX を読み込むときは、mmd_tools の物理演算をビルドせず、そのまま解析してください。モデルの剛体グループとジョイントを使いたい場合は、プロモードで「PMX 刚体接管」をオンにします。剛体のばねと減衰の値は引き継がれません。

VRM では、プロモードで「读取 VRM 弹簧骨」をオンにして元の `.vrm` ファイルを選ぶと、スプリングボーンとコライダーを読み込みます。

### カットの切り替え

キャラクターが瞬間移動するフレームやカットが変わるフレームでは、プロモードの「当前帧设切镜」を押してください。髪が引きずられるのを防げます。

すべての設定は[アドオンの README](hosts/blender/README.md)（英語）にあります。

## Unreal Engine 5 での使い方

[ビルド](#ビルド)にあるツールを用意してから、次を実行します。

```bat
tools\build.cmd msvc Release
tools\build_ue5_plugin.cmd
```

1. `build\ue5_pkg\MiyuraUE` をプロジェクトの `Plugins` フォルダーにコピーする
2. Data Asset を Miyura Rig Asset クラスで作り、Source Mesh を設定して Analyze を押す
3. アニメーションブループリントで、元のポーズの後ろに Miyura Chain Physics ノードをつなぎ、Rig Asset を指定する

髪の揺れ方は Rig Asset の Feel で調整します。項目は Blender と同じ四つで、Soft が柔らかさ、Settle が止まり方、Float が軽さ、Swing Limit が揺れ幅の上限です。スカートとマントは Presets で生地を選びます。再生中に変えてもすぐに反映されます。

風、タイムスケール、ブレンドの重みはノードの入力です。カットの切り替えやテレポートのときは Reset Dynamics でリセットしてください。

エンジンが既定の場所にない場合は、環境変数 `UE_ROOT` を設定します。詳しくは[プラグインの README](hosts/ue5/README.md)（英語）を見てください。

Blender で調整した設定は Unreal に持っていけます。プロモードの「导出 .miyura」で書き出し、Unreal の Rig Asset で読み込みます。同じモデルを使ってください。

## C API

`miyura.dll` と `rig/presets/` の JSON 二つを使います。ヘッダーは [miyura_rig.h](rig/include/miyura_rig/miyura_rig.h) で、C では C11 としてコンパイルします。次の例ではエラー処理を省いています。

```c
#include "miyura_rig/miyura_rig.h"

MiyuraRigContext* rig;
miyura_rig_create(&rig);
miyura_rig_load_presets(rig, presets, presets_len, &err);
miyura_rig_load_rules(rig, rules, rules_len, &err);

/* この例は右手系、Y が上、単位はメートル。違う場合は axis_map と unit_scale を変える */
MiyuraRigHostConvention host = {sizeof host};
host.axis_map[0] = host.axis_map[4] = host.axis_map[8] = 1.0;
host.unit_scale = 1.0;
miyura_rig_set_host_convention(rig, &host, &err);

MiyuraRigSkeletonDesc skeleton = {sizeof skeleton};
skeleton.bone_count = bone_count;
skeleton.bones = bones;                  /* 名前と親ボーン */
skeleton.rest_matrices = rest;           /* ボーンごとに 4x4、行優先 */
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

/* 毎フレーム：アニメーションのボーン行列を渡し、揺れるボーンのローカル回転を受け取る */
MiyuraRigStepOptions step;
miyura_rig_step_options_default(&step);
step.dt_seconds = dt;
step.frame_index = frame;
miyura_rig_session_step_online(session, matrices, NULL, &step, rotations, positions, &err);
```

コライダーをメッシュに合わせるには、チェーンを探す前に `miyura_rig_set_skin` を呼びます。出力の各行がどのボーンかは `miyura_rig_session_get_output_bones` で調べます。そのままコンパイルできる例は [test_rig_abi_c.c](tests/test_rig_abi_c.c) にあります。

スケルトンの解析が不要で、ソルバーだけを使う場合は `miyura_kernel.dll` と [miyura.h](include/miyura/miyura.h) を使ってください。

## ビルド

必要なもの：

- Visual Studio 2022（C++ デスクトップ開発）
- CMake 3.20 以降
- Python 3。Blender 関連のテストには NumPy も必要

```bat
tools\build.cmd msvc Release
```

全体をビルドしてテストも実行します。DLL は `build\msvc\Release` にできます。`msvc` を `clang` に変えると clang-cl でビルドします。

Blender アドオンを自分でパッケージするときは、続けて `tools\package_blender.cmd` を実行します。zip は `build\dist` にできます。

## 0.1.2 からの移行

- 腕と体に挟まれた髪や、揺れの上限まで曲がって体に当たった髪が、震え続けなくなり、めり込みも浅くなりました
- ハイキックのあと、スカートが脚の間に挟まったままになりにくくなりました
- 見つけられる髪とスカートが増え、左右の毛先もそろいやすくなりました。体を認識できない骨格で、手足を髪と間違えることもなくなりました
- Unreal で、1 列にボーンが 1〜2 本しかない短いスカートが固まらなくなりました
- 動きは 0.1.2 と少し変わります。作業途中のカットは、0.1.2 のまま仕上げることをおすすめします
- 0.1.2 の `.miyura` は開けます。認識とスカートの改善を使うには、もう一度分析して書き出してください。一部のコンパクト形式は拒否される（426）ので、その場合も書き出し直してください。0.1.3 で書き出したファイルは 0.1.2 では開けません
- `miyura.h` を直接使うプログラムは、新しいヘッダーでビルドし直してください。`MiyuraChainNodeDesc` が大きくなりました

## 0.1.1 からの移行

- 髪は束ごとにまとめて計算し、スカートとマントは布になったので、揺れ方が以前と変わります
- 体が止まると、髪とスカートも落ち着くようになりました
- 古いプロジェクトを Blender で開くと、0.1.1 のデータが見つかったとパネルに出ます。「迁移 0.1.1 数据」を押すと変換します。元のデータはシーンに残ります
- 新しい `.miyura` ファイルは `miyura.asset/3` です。v2 はそのまま使えます。v1 は移行が必要です
- 作業途中のカットは、0.1.1 のまま仕上げることをおすすめします

## 関連プロジェクト

- [MMDKit](https://github.com/amamegurine/MMDKit)：Unreal Engine 5.8 で MMD 動画を作るためのツールキット。Miyura ノードで計算した髪とスカートを録画し、チェックしてからアニメーションにベイクできます

## ライセンス

| | ライセンス |
|---|---|
| ソルバー、Unreal プラグイン、テスト、ツール | MPL-2.0 |
| ヘッダー、スキーマ、サンプル、プリセット | MIT |
| Blender アドオン | GPL-3.0-or-later |
| ドキュメント | CC-BY-4.0 |
| `assets/` の画像 | 無断転載禁止 |

詳しくは [COPYRIGHT.md](COPYRIGHT.md) を見てください。
