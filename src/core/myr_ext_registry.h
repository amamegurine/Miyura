// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 扩展注册入口：X1–X10 各自在 src/core/ext_xN.cpp 中定义描述符（编号 1..10）。
// 尚未实现的扩展返回 nullptr，核心按未知扩展拒收（③ EXT_ID → MIYURA_ERR_UNSUPPORTED_VERSION）。
// 每个扩展只改自己的 ext_xN.cpp（及可选的 ext_xN.h），不改本文件与 ext.cpp，以便并行实现。
#pragma once

#include "core/myr_ext.h"

namespace miyura {
namespace ext {

const ExtDescriptor* x1_descriptor();   // X1  逐节点刚度/阻尼/重力倍乘（K1）
const ExtDescriptor* x2_descriptor();   // X2  相邻链横向连携（P2 整实例一次）
const ExtDescriptor* x3_descriptor();   // X3  位移包络与单侧背挡（P2 按链）
const ExtDescriptor* x4_descriptor();   // X4  扩展碰撞体与表面摩擦（C/D-内联、V1）
const ExtDescriptor* x5_descriptor();   // X5  参考系解算、惯性分离与瞬移保护（K2）
const ExtDescriptor* x6_descriptor();   // X6  广义重力与静止保型（F1）
const ExtDescriptor* x7_descriptor();   // X7  平滑椭圆锥限位（H1）
const ExtDescriptor* x8_descriptor();   // X8  轴向弹性伸缩（K3）
const ExtDescriptor* x9_descriptor();   // X9  链间轻量互撞（P3 整实例一次）
const ExtDescriptor* x10_descriptor();  // X10 外部节点抓取与目标牵引（P2 按链）
const ExtDescriptor* x11_descriptor();  // X11 C4 联合点投影与侧别历史（P3 / J1 / Z1 按链）
const ExtDescriptor* x12_descriptor();  // X12 下摆延伸碰撞代理点（按链）
const ExtDescriptor* x7_v2_descriptor();  // X7 第 2 版

// 同一编号的后续版本（基础版本之外）。返回 nullptr 表示该版本未实现。
const ExtDescriptor* extra_version(uint32_t extension_id, uint32_t version);

}  // namespace ext
}  // namespace miyura
