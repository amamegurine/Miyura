// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 状态块快照（v1.1 按规格修订）：128 字节小端包头 + 负载
// （基础区 + 扩展区（扩展非空时）+ 112 字节元信息区）。实现见 state_io.cpp。
#pragma once

#include <cstdint>

#include "core/myr_instance.h"

namespace miyura {

// 快照总字节数 = 128 + 基础区 + 扩展区 + 112（miyura_query_state_size 与 MiyuraInstanceLayout.state_bytes 同值）
uint32_t snapshot_size(const MiyuraInstance* inst);
// 写出快照（buf 至少 snapshot_size 字节，调用方已校验）
void snapshot_write(const MiyuraInstance* inst, uint8_t* buf);
// ①..⑩ 顺序校验；全部通过后按规格“加载状态”列整块替换状态块（当前参数不变）。
// 任一步失败返回 MIYURA_ERR_INVALID_STATE_BLOB，实例逐位不变。零堆分配。
MiyuraStatus snapshot_load(MiyuraInstance* inst, const uint8_t* buf, uint32_t bytes);

}  // namespace miyura
