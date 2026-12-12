// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// v1.1 五项摘要。全部零堆分配：只用栈上 Sha256 与实例预留的拓扑投影暂存区。
//   topology_digest：逐链交错的纯整数拓扑流（不含 float、不含扩展）
//   config_topology_digest：时间适配层 + 启用扩展按 id 升序的 (id, version, topology_bytes, 投影字节)
//   model_digest（输入为当前参数）
//   config_ext_digest（输入为当前参数）
//   params_digest：前两者的统一指纹
#pragma once

#include <cstdint>

#include "core/myr_ext.h"
#include "core/myr_instance.h"
#include "miyura/miyura.h"

namespace miyura {

void compute_topology_digest(const MiyuraModelDesc* model, uint32_t profile_version, uint8_t out[32]);

// scratch 至少 max(slots[i].topology_bytes) 字节（实例预留的 topo_scratch 前半）。
void compute_config_topology_digest(const MiyuraTimeAdapterConfig& ta, const ext::ExtTable& table, uint8_t* scratch,
                                    uint8_t out[32]);

void compute_params_digest(const uint8_t model_digest[32], const uint8_t config_ext_digest[32], uint8_t out[32]);

// 创建时：写入五项（cfg 已通过校验，inst 的扩展表与 topo_scratch 已就绪）
void digests_init(MiyuraInstance* inst, const MiyuraInstanceConfig* cfg);
// 热更新成功时：按新当前参数重算三项全量/参数摘要（两项拓扑摘要恒定）
void digests_refresh_params(MiyuraInstance* inst, const MiyuraInstanceConfig* new_cfg);

}  // namespace miyura
