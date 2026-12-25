// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MIT
/* ABI 1.3 field codes of the v1 family. Generated. */
#pragma once
#ifndef MIYURA_V1_FIELD_CODES_H
#define MIYURA_V1_FIELD_CODES_H

#include <stdint.h>

/* ---- 0x0000 通用 ---- */
#define MIYURA_V1_FIELD_NONE                                   0x00000000u /* 无字段 */

/* ---- 配置 0x01xx ---- */
#define MIYURA_V1_FIELD_CONFIG_PTR                             0x00000101u /* 配置指针 */
#define MIYURA_V1_FIELD_CONFIG_STRUCT_SIZE                     0x00000102u /* 配置结构体大小 */
#define MIYURA_V1_FIELD_CONFIG_PROFILE_VERSION                 0x00000103u /* 配置档位版本 */
#define MIYURA_V1_FIELD_CONFIG_RUN_MODE                        0x00000104u /* 运行模式 */
#define MIYURA_V1_FIELD_CONFIG_EXTENSION_COUNT                 0x00000105u /* 扩展数量 */
#define MIYURA_V1_FIELD_CONFIG_MODEL                           0x00000106u /* 模型 */
#define MIYURA_V1_FIELD_CONFIG_EXTENSIONS                      0x00000107u /* 扩展列表 */
#define MIYURA_V1_FIELD_CONFIG_DIAG_FLAGS                      0x00000108u /* 诊断标志 */
#define MIYURA_V1_FIELD_CONFIG_DIAG_RESERVED                   0x00000109u /* 诊断保留字段 */

/* ---- 时间适配 0x02xx ---- */
#define MIYURA_V1_FIELD_TA_STRUCT_SIZE                         0x00000201u /* 时间适配结构体大小 */
#define MIYURA_V1_FIELD_TA_POLICY                              0x00000202u /* 时间适配策略 */
#define MIYURA_V1_FIELD_TA_REF_FRAME_RATE_HZ                   0x00000203u /* 参考帧率（Hz） */
#define MIYURA_V1_FIELD_TA_FIXED_STEP_REF_FRAMES               0x00000204u /* 固定步长参考帧数 */
#define MIYURA_V1_FIELD_TA_MAX_SUBSTEPS                        0x00000205u /* 最大子步数 */
#define MIYURA_V1_FIELD_TA_MAX_VARIABLE_STEP_REF_FRAMES        0x00000206u /* 可变步长最大参考帧数 */
#define MIYURA_V1_FIELD_TA_TELEPORT_DISTANCE_THRESHOLD         0x00000207u /* 瞬移距离阈值 */
#define MIYURA_V1_FIELD_TA_TELEPORT_ANGLE_THRESHOLD_RAD        0x00000208u /* 瞬移角度阈值（弧度） */

/* ---- 模型 0x03xx ---- */
#define MIYURA_V1_FIELD_MODEL_STRUCT_SIZE                      0x00000301u /* 模型结构体大小 */
#define MIYURA_V1_FIELD_MODEL_CHAIN_COUNT                      0x00000302u /* 链数量 */
#define MIYURA_V1_FIELD_MODEL_CHAINS                           0x00000303u /* 链列表 */

/* ---- 链 0x04xx ---- */
#define MIYURA_V1_FIELD_CHAIN_STRUCT_SIZE                      0x00000401u /* 链结构体大小 */
#define MIYURA_V1_FIELD_CHAIN_HAS_EXTERNAL_PARENT              0x00000402u /* 是否有外部父级 */
#define MIYURA_V1_FIELD_CHAIN_COLLISION_MODE                   0x00000403u /* 碰撞模式 */
#define MIYURA_V1_FIELD_CHAIN_COMPUTE_MODE                     0x00000404u /* 计算模式 */
#define MIYURA_V1_FIELD_CHAIN_FIRST_PASS_PRIORITY              0x00000405u /* 首遍优先级 */
#define MIYURA_V1_FIELD_CHAIN_STAGE_A_REFRESH_MATRICES         0x00000406u /* 阶段 A 矩阵刷新标志 */
#define MIYURA_V1_FIELD_CHAIN_HAS_TERMINAL_BONE               0x00000407u /* 是否有终端骨 */
#define MIYURA_V1_FIELD_CHAIN_RESERVED0                        0x00000408u /* 保留 0 */
#define MIYURA_V1_FIELD_CHAIN_PARENT_REF_CHAIN_INDEX           0x00000409u /* 父引用：链下标 */
#define MIYURA_V1_FIELD_CHAIN_PARENT_REF_NODE_INDEX            0x0000040Au /* 父引用：节点下标 */
#define MIYURA_V1_FIELD_CHAIN_PARENT_REF_IS_TERMINAL           0x0000040Bu /* 父引用：是否终端 */
#define MIYURA_V1_FIELD_CHAIN_PARENT_REF_RESERVED              0x0000040Cu /* 父引用：保留 */
#define MIYURA_V1_FIELD_CHAIN_NODE_COUNT                       0x0000040Du /* 节点数 */
#define MIYURA_V1_FIELD_CHAIN_TARGET_CHAIN_INDEX               0x0000040Eu /* 目标链下标 */
#define MIYURA_V1_FIELD_CHAIN_ROOT_RADIUS                      0x0000040Fu /* 根半径 */
#define MIYURA_V1_FIELD_CHAIN_TERMINAL_LENGTH                  0x00000410u /* 终端骨长度 */
#define MIYURA_V1_FIELD_CHAIN_LOCAL_ROOT_OFFSET                0x00000411u /* 根局部偏移 */
#define MIYURA_V1_FIELD_CHAIN_BASE_ROOT_ROTATION               0x00000412u /* 根基础旋转 */
#define MIYURA_V1_FIELD_CHAIN_INIT_ROOT_ROTATION               0x00000413u /* 根初始旋转 */
#define MIYURA_V1_FIELD_CHAIN_DIRECTIONAL_FORCE_DIR_LOCAL      0x00000414u /* 定向力方向（局部） */
#define MIYURA_V1_FIELD_CHAIN_GRAVITY                          0x00000415u /* 重力 */
#define MIYURA_V1_FIELD_CHAIN_STIFFNESS                        0x00000416u /* 刚度 */
#define MIYURA_V1_FIELD_CHAIN_WIND_COEFF                       0x00000417u /* 风力系数 */
#define MIYURA_V1_FIELD_CHAIN_FRICTION                         0x00000418u /* 摩擦 */
#define MIYURA_V1_FIELD_CHAIN_AIR_RESISTANCE                   0x00000419u /* 空气阻力 */
#define MIYURA_V1_FIELD_CHAIN_WETNESS                          0x0000041Au /* 湿度 */
#define MIYURA_V1_FIELD_CHAIN_MOVE_CANCEL                      0x0000041Bu /* 移动抵消 */
#define MIYURA_V1_FIELD_CHAIN_PRIMARY_COLLIDER_COUNT           0x0000041Cu /* 主碰撞体数量 */
#define MIYURA_V1_FIELD_CHAIN_SECONDARY_ENV_COLLIDER_COUNT     0x0000041Du /* 二级环境碰撞体数量 */
#define MIYURA_V1_FIELD_CHAIN_RESERVED1                        0x0000041Eu /* 保留 1 */
#define MIYURA_V1_FIELD_CHAIN_NODES                            0x0000041Fu /* 节点列表 */
#define MIYURA_V1_FIELD_CHAIN_PRIMARY_COLLIDERS                0x00000420u /* 主碰撞体列表 */
#define MIYURA_V1_FIELD_CHAIN_SECONDARY_ENV_COLLIDERS          0x00000421u /* 二级环境碰撞体列表 */
#define MIYURA_V1_FIELD_CHAIN_PRIMARY_COLLIDER_MIN_NODE        0x00000422u /* 主碰撞体起始节点 */
#define MIYURA_V1_FIELD_CHAIN_SECONDARY_COLLIDER_MIN_NODE      0x00000423u /* 二级环境碰撞体起始节点 */
#define MIYURA_V1_FIELD_CHAIN_FLAGS                            0x00000424u /* 链标志位 */
#define MIYURA_V1_FIELD_CHAIN_RESERVED2                        0x00000425u /* 保留 2 */
#define MIYURA_V1_FIELD_CHAIN_PRIMARY_COLLIDER_REF_FLAGS       0x00000426u /* 主碰撞体逐引用标志 */
#define MIYURA_V1_FIELD_CHAIN_SECONDARY_COLLIDER_REF_FLAGS     0x00000427u /* 二级环境碰撞体逐引用标志 */
#define MIYURA_V1_FIELD_CHAIN_RETENTION_K                      0x00000428u /* 保留率参数 */
#define MIYURA_V1_FIELD_CHAIN_RESERVED3                        0x00000429u /* 保留 3（增补二） */
#define MIYURA_V1_FIELD_CHAIN_PRIMARY_COLLIDER_NODE_EXCLUDE_MASK 0x0000042Au /* 主列表节点排除掩码 */
#define MIYURA_V1_FIELD_CHAIN_SECONDARY_COLLIDER_NODE_EXCLUDE_MASK 0x0000042Bu /* 二级环境列表节点排除掩码 */

/* ---- 节点 0x05xx ---- */
#define MIYURA_V1_FIELD_NODE_STRUCT_SIZE                       0x00000501u /* 节点结构体大小 */
#define MIYURA_V1_FIELD_NODE_REST_LENGTH                       0x00000502u /* 静止长度 */
#define MIYURA_V1_FIELD_NODE_COLLISION_RADIUS                  0x00000503u /* 碰撞半径 */
#define MIYURA_V1_FIELD_NODE_WEIGHT                            0x00000504u /* 权重 */
#define MIYURA_V1_FIELD_NODE_INERTIA_CANCEL                    0x00000505u /* 惯性抵消 */
#define MIYURA_V1_FIELD_NODE_REST_LOCAL_TARGET                 0x00000506u /* 静止局部目标 */
#define MIYURA_V1_FIELD_NODE_DIRECTIONAL_FORCE_MAG             0x00000507u /* 定向力幅值 */
#define MIYURA_V1_FIELD_NODE_DIRECTIONAL_FORCE_SCALE           0x00000508u /* 定向力缩放 */
#define MIYURA_V1_FIELD_NODE_HINGE_MIN                         0x00000509u /* 铰链最小角 */
#define MIYURA_V1_FIELD_NODE_HINGE_MAX                         0x0000050Au /* 铰链最大角 */
#define MIYURA_V1_FIELD_NODE_ROTATION_AXIS_ORDER               0x0000050Bu /* 旋转轴顺序 */
#define MIYURA_V1_FIELD_NODE_RESERVED                          0x0000050Cu /* 保留 */
#define MIYURA_V1_FIELD_NODE_COMPANION_COUNT                   0x0000050Du /* 同伴数量 */
#define MIYURA_V1_FIELD_NODE_COMPANIONS                        0x0000050Eu /* 同伴列表 */
#define MIYURA_V1_FIELD_NODE_COMPANION_CHAIN_INDEX             0x0000050Fu /* 同伴链下标 */
#define MIYURA_V1_FIELD_NODE_COMPANION_NODE_INDEX              0x00000510u /* 同伴节点下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_ENABLED                    0x00000511u /* 朝向参考是否启用 */
#define MIYURA_V1_FIELD_NODE_ORIENT_RESERVED                   0x00000512u /* 朝向参考保留 */
#define MIYURA_V1_FIELD_NODE_ORIENT_LOCAL_CORRECTION           0x00000513u /* 朝向参考局部校正（先于目标子字段编码） */

/* 节点朝向参考五目标：编码 = BASE + 4*t + s；t: N=0,U=1,D=2,L=3,R=4；s: chain_index=0,node_index=1,is_terminal=2,reserved=3 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_BASE                0x0520u     /* 朝向目标编码基址 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET(t, s) (MIYURA_V1_FIELD_NODE_ORIENT_TARGET_BASE + 4u*(t) + (s))

/* 目标 N（t=0） */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_N_CHAIN_INDEX       0x00000520u /* N 目标：链下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_N_NODE_INDEX        0x00000521u /* N 目标：节点下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_N_IS_TERMINAL       0x00000522u /* N 目标：是否终端 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_N_RESERVED          0x00000523u /* N 目标：保留 */
/* 目标 U（t=1） */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_U_CHAIN_INDEX       0x00000524u /* U 目标：链下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_U_NODE_INDEX        0x00000525u /* U 目标：节点下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_U_IS_TERMINAL       0x00000526u /* U 目标：是否终端 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_U_RESERVED          0x00000527u /* U 目标：保留 */
/* 目标 D（t=2） */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_D_CHAIN_INDEX       0x00000528u /* D 目标：链下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_D_NODE_INDEX        0x00000529u /* D 目标：节点下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_D_IS_TERMINAL       0x0000052Au /* D 目标：是否终端 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_D_RESERVED          0x0000052Bu /* D 目标：保留 */
/* 目标 L（t=3） */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_L_CHAIN_INDEX       0x0000052Cu /* L 目标：链下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_L_NODE_INDEX        0x0000052Du /* L 目标：节点下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_L_IS_TERMINAL       0x0000052Eu /* L 目标：是否终端 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_L_RESERVED          0x0000052Fu /* L 目标：保留 */
/* 目标 R（t=4） */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_R_CHAIN_INDEX       0x00000530u /* R 目标：链下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_R_NODE_INDEX        0x00000531u /* R 目标：节点下标 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_R_IS_TERMINAL       0x00000532u /* R 目标：是否终端 */
#define MIYURA_V1_FIELD_NODE_ORIENT_TARGET_R_RESERVED          0x00000533u /* R 目标：保留 */

/* ---- 主碰撞体 0x06xx ---- */
#define MIYURA_V1_FIELD_PRIMARY_TYPE                           0x00000601u /* 类型 */
#define MIYURA_V1_FIELD_PRIMARY_BONE_ID_A                      0x00000602u /* 骨 ID A */
#define MIYURA_V1_FIELD_PRIMARY_BONE_ID_B                      0x00000603u /* 骨 ID B */
#define MIYURA_V1_FIELD_PRIMARY_RADIUS                         0x00000604u /* 半径 */
#define MIYURA_V1_FIELD_PRIMARY_POINT_A                        0x00000605u /* 端点 A */
#define MIYURA_V1_FIELD_PRIMARY_POINT_B                        0x00000606u /* 端点 B */

/* ---- 二级碰撞体 0x07xx（与主碰撞体同序） ---- */
#define MIYURA_V1_FIELD_SECONDARY_TYPE                         0x00000701u /* 类型 */
#define MIYURA_V1_FIELD_SECONDARY_BONE_ID_A                    0x00000702u /* 骨 ID A */
#define MIYURA_V1_FIELD_SECONDARY_BONE_ID_B                    0x00000703u /* 骨 ID B */
#define MIYURA_V1_FIELD_SECONDARY_RADIUS                       0x00000704u /* 半径 */
#define MIYURA_V1_FIELD_SECONDARY_POINT_A                      0x00000705u /* 端点 A */
#define MIYURA_V1_FIELD_SECONDARY_POINT_B                      0x00000706u /* 端点 B */

/* ---- 扩展条目 0x08xx ---- */
#define MIYURA_V1_FIELD_EXT_STRUCT_SIZE                        0x00000801u /* 扩展结构体大小 */
#define MIYURA_V1_FIELD_EXT_ID                                 0x00000802u /* 扩展 ID */
#define MIYURA_V1_FIELD_EXT_VERSION                            0x00000803u /* 扩展版本 */
#define MIYURA_V1_FIELD_EXT_PARAMS_BYTES                       0x00000804u /* 参数块字节数 */
#define MIYURA_V1_FIELD_EXT_PARAMS                             0x00000805u /* 参数块 */
#define MIYURA_V1_FIELD_EXT_DUPLICATE_ID                       0x00000806u /* 扩展 ID 重复 */
#define MIYURA_V1_FIELD_EXT_PARAMS_BLOCK_SIZE                  0x00000807u /* 参数块大小 */
#define MIYURA_V1_FIELD_EXT_PROFILE_MISMATCH                   0x00000808u /* 扩展档位不匹配 */
#define MIYURA_V1_FIELD_EXT_STATE_BYTES                        0x00000809u /* 扩展状态字节数超限 */
#define MIYURA_V1_FIELD_EXT_FRAME_ORDER                        0x0000080Au /* 每帧扩展块顺序非法（非严格升序/重复） */
#define MIYURA_V1_FIELD_EXT_FRAME_NOT_ENABLED                  0x0000080Bu /* 每帧扩展块对应扩展未启用 */

/* ---- 实例级 0x09xx ---- */
#define MIYURA_V1_FIELD_INSTANCE_COMPANION_TOTAL               0x00000901u /* 同伴总数 */
#define MIYURA_V1_FIELD_INSTANCE_COLLISION_BONE_TOTAL          0x00000902u /* 碰撞骨总数 */
#define MIYURA_V1_FIELD_INSTANCE_STATE_BYTES                   0x00000903u /* 实例总状态字节数超限 */

/* ---- 私有扩展内部 0x0Axx（不左移，由 substage 区分） ---- */
#define MIYURA_V1_FIELD_EXT_PRIVATE_PARAMS                     0x00000A01u /* 私有扩展内部错误（⑨(h1)/⑨(i2)/⑨(j)） */

/* ---- 扩展内部字段编码 ---- */
#define MIYURA_V1_FIELD_EXT_LOCAL_TOPOLOGY_DIFF                0x7FFFu     /* 扩展拓扑投影差异（⑨(j)，永久保留） */
/* 官方扩展内部字段：(extension_id << 16) | local_code；local_code 合法范围 0x0001..0x7FFE 与 0x8000..0xFFFF */
#define MIYURA_V1_FIELD_EXT_CODE(id, local) ((uint32_t)(((uint32_t)(id) << 16) | ((uint32_t)(local) & 0xFFFFu)))

#endif /* MIYURA_V1_FIELD_CODES_H */
