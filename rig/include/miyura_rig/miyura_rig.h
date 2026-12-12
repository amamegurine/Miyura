// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MIT
/*
 * miyura_rig 公开 C ABI（rig ABI v1.5）
 *
 *
 * 纯 C11 头文件：只用定长整数、binary32 float、原生指针与纯数据结构体。
 * 约定：
 *   - 凡由调用方传入或接收的结构体，偏移 0 为 uint32_t struct_size，只能在尾部追加字段；
 *     调用方填 sizeof(本版本结构体)，库只接受 struct_size >= 本版本大小，并只读写本版本已有的字段。
 *   - 字符串一律“指针 + 字节长度”（UTF-8，不要求 NUL 结尾）。库返回的字符串由调用方按查询到的大小
 *     提供缓冲（先传 buf = NULL 查询 needed，再分配；needed 不含结尾 NUL，写入时补 NUL）。
 *   - 零全局可变状态。不同 MiyuraRigContext 可在不同线程并发使用；同一上下文的载入类调用
 *     （load_*）不得与该上下文上的其它调用并发，查询类调用之间可并发。
 *   - 调用不会让 C++ 异常越过边界；内存不足返回 MIYURA_RIG_ERR_OUT_OF_MEMORY，上下文保持调用前的状态。
 *   - 失败时不写任何输出（错误记录除外）。
 *
 * 两类接口：
 *   1. 建模期：MiyuraRigContext（本文件当前提供：规则、预设、曲线、风；宿主约定、骨架载入、链发现、分组、
 *      碰撞体映射与按链选择、初始穿插预检、模型构建与索引映射表）。
 *   2. 帧级：MiyuraRigSession（step_online / bake_offline，连续扁平数组）——由后续版本追加，
 *      入口名一律以 miyura_rig_session_ 开头，结构体一律以 MiyuraRigSession 开头，此处只声明不透明类型。
 */
#ifndef MIYURA_RIG_MIYURA_RIG_H
#define MIYURA_RIG_MIYURA_RIG_H

#include <stddef.h>
#include <stdint.h>

#if defined(_WIN32) || defined(__CYGWIN__)
#  if defined(MIYURA_RIG_BUILD_SHARED)
#    define MIYURA_RIG_API __declspec(dllexport)
#  elif defined(MIYURA_RIG_USE_SHARED)
#    define MIYURA_RIG_API __declspec(dllimport)
#  else
#    define MIYURA_RIG_API
#  endif
#else
#  if defined(MIYURA_RIG_BUILD_SHARED)
#    define MIYURA_RIG_API __attribute__((visibility("default")))
#  else
#    define MIYURA_RIG_API
#  endif
#endif

#if defined(__cplusplus)
#  define MIYURA_RIG_STATIC_ASSERT(c, m) static_assert(c, m)
#else
#  define MIYURA_RIG_STATIC_ASSERT(c, m) _Static_assert(c, m)
#endif

#ifdef __cplusplus
extern "C" {
#endif

#define MIYURA_RIG_ABI_MAJOR 1u
#define MIYURA_RIG_ABI_MINOR 5u  /* 1.1：时间策略 4、会话诊断位、核心帧统计转调、构建位 1024 / 2048；
                                   1.2：X4 第 2 版保持的两个错误码；
                                   1.3：角色资产 .miyura 导出 / 读入；
                                   1.4：单链关闭碰撞（set_chain_collision_enabled / CHAIN_FLAG_COLLISION_DISABLED /
                                        SEL_DROP_DISABLED）与 PMX 跳过静态刚体（PHYS_FLAG_SKIP_STATIC_COLLIDERS）；
                                   1.5：会话级水平地面
                                        miyura_rig_session_set_ground / get_ground；
                                        跨链目标 set_chain_target / auto_target_chains / get_chain_target（G10）、
                                        同伴引用 set / get_chain_companions（G2）、X4 自动内含形状 auto_x4_containment 与
                                        网格拟合 TAPERED_LIMBS 标志（G11）；后续工作包在此续记 */

/* ====================================================================== 状态码 */
typedef int32_t MiyuraRigStatus;

#define MIYURA_RIG_OK                       ((MiyuraRigStatus)0)
#define MIYURA_RIG_ERR_NULL_POINTER         ((MiyuraRigStatus)1)
#define MIYURA_RIG_ERR_INVALID_STRUCT_SIZE  ((MiyuraRigStatus)2)
#define MIYURA_RIG_ERR_INVALID_ARGUMENT     ((MiyuraRigStatus)3)
#define MIYURA_RIG_ERR_JSON_SYNTAX          ((MiyuraRigStatus)4)   /* JSON 文本不合法（含深度、数字范围） */
#define MIYURA_RIG_ERR_SCHEMA               ((MiyuraRigStatus)5)   /* 结构、类型、必填、未知字段、取值范围 */
#define MIYURA_RIG_ERR_UNSUPPORTED_VERSION  ((MiyuraRigStatus)6)   /* schema_version 不被支持 */
#define MIYURA_RIG_ERR_NEEDS_EXTENSION      ((MiyuraRigStatus)7)   /* 保留：X1 接入后不再产生 */
#define MIYURA_RIG_ERR_BUFFER_TOO_SMALL     ((MiyuraRigStatus)8)
#define MIYURA_RIG_ERR_NOT_FOUND            ((MiyuraRigStatus)9)
#define MIYURA_RIG_ERR_LIMIT_EXCEEDED       ((MiyuraRigStatus)10)
#define MIYURA_RIG_ERR_OUT_OF_MEMORY        ((MiyuraRigStatus)11)
#define MIYURA_RIG_ERR_INTERNAL             ((MiyuraRigStatus)12)
#define MIYURA_RIG_ERR_WRONG_STATE          ((MiyuraRigStatus)13)  /* 调用次序错误：前置阶段尚未完成 */
#define MIYURA_RIG_ERR_CORE_REJECTED        ((MiyuraRigStatus)14)  /* 核心 miyura_create 拒绝了生成的模型（见 MiyuraRigError.core_status） */
#define MIYURA_RIG_ERR_UNSUPPORTED          ((MiyuraRigStatus)15)  /* 功能尚不支持（如设置尚未接入的扩展） */
#define MIYURA_RIG_ERR_CACHE_MISS           ((MiyuraRigStatus)16)  /* 快照缓存跳转目标帧超出缓存覆盖范围 */
#define MIYURA_RIG_ERR_NO_CHAINS            ((MiyuraRigStatus)17)  /* 构建时没有任何可建的链（静态 / 道具模型）；不是故障，宿主应提示而非报错（MiyuraRigError.code = CODE_NO_CHAINS） */

/* ====================================================================== 详细错误码（MiyuraRigError.code） */
#define MIYURA_RIG_CODE_NONE                       0u
/* JSON 语法 */
#define MIYURA_RIG_CODE_JSON_EMPTY_DOCUMENT        100u
#define MIYURA_RIG_CODE_JSON_UNEXPECTED_END        101u
#define MIYURA_RIG_CODE_JSON_UNEXPECTED_CHARACTER  102u
#define MIYURA_RIG_CODE_JSON_TRAILING_COMMA        103u
#define MIYURA_RIG_CODE_JSON_COMMENT               104u
#define MIYURA_RIG_CODE_JSON_DUPLICATE_KEY         105u
#define MIYURA_RIG_CODE_JSON_INVALID_UTF8          106u
#define MIYURA_RIG_CODE_JSON_TOO_DEEP              107u
#define MIYURA_RIG_CODE_JSON_BAD_NUMBER            108u
#define MIYURA_RIG_CODE_JSON_NUMBER_OUT_OF_RANGE   109u
#define MIYURA_RIG_CODE_JSON_BAD_ESCAPE            110u
#define MIYURA_RIG_CODE_JSON_BAD_SURROGATE         111u
#define MIYURA_RIG_CODE_JSON_CONTROL_CHARACTER     112u
#define MIYURA_RIG_CODE_JSON_TRAILING_GARBAGE      113u
#define MIYURA_RIG_CODE_JSON_DOCUMENT_TOO_LARGE    114u
/* 规则 / 预设校验 */
#define MIYURA_RIG_CODE_TYPE_MISMATCH              200u
#define MIYURA_RIG_CODE_MISSING_REQUIRED           201u
#define MIYURA_RIG_CODE_UNKNOWN_FIELD              202u
#define MIYURA_RIG_CODE_OUT_OF_RANGE               203u
#define MIYURA_RIG_CODE_BAD_ENUM                   204u
#define MIYURA_RIG_CODE_UNSUPPORTED_SCHEMA_VERSION 205u
#define MIYURA_RIG_CODE_DUPLICATE_NAME             206u
#define MIYURA_RIG_CODE_BAD_PATTERN                207u
#define MIYURA_RIG_CODE_BAD_CURVE                  208u
#define MIYURA_RIG_CODE_NEEDS_X1_EXTENSION         209u  /* 已不再产生：X1 已接入，预设里的逐节点倍乘直接生效 */
#define MIYURA_RIG_CODE_EMPTY_VALUE                210u
#define MIYURA_RIG_CODE_LIMIT_EXCEEDED             211u
#define MIYURA_RIG_CODE_HINGE_ORDER                212u
#define MIYURA_RIG_CODE_EXT_CONFLICT               213u  /* 同一扩展在 nodes（旧写法）与 extensions 两处同时给出 */
#define MIYURA_RIG_CODE_EXT_NOT_IMPLEMENTED        214u  /* 扩展已登记但本库尚未接入 */
#define MIYURA_RIG_CODE_EXT_INSTANCE_FIELD         215u  /* 实例级字段不得写在预设里 */
/* 调用参数 */
#define MIYURA_RIG_CODE_BAD_NODE_COUNT             300u
#define MIYURA_RIG_CODE_BAD_SEGMENT_LENGTH         301u
#define MIYURA_RIG_CODE_ZERO_ARC_LENGTH            302u
#define MIYURA_RIG_CODE_BAD_WIND_PARAM             303u
#define MIYURA_RIG_CODE_NOT_FOUND                  304u
#define MIYURA_RIG_CODE_BAD_INDEX                  305u
#define MIYURA_RIG_CODE_BAD_CURVE_ID               306u
#define MIYURA_RIG_CODE_BAD_TEXT_FIELD             307u
/* 建模期（宿主约定 / 骨架 / 链 / 碰撞体 / 模型） */
#define MIYURA_RIG_CODE_BAD_HOST_CONVENTION        400u  /* 轴映射不是有符号置换矩阵、系数非有限、枚举越界等 */
#define MIYURA_RIG_CODE_BAD_MATRIX                 401u  /* 非有限，或底行不是 (0,0,0,1) */
#define MIYURA_RIG_CODE_NON_RIGID                  402u  /* 去缩放正交化失败：退化或镜像（行列式为负） */
#define MIYURA_RIG_CODE_BAD_SKELETON               403u  /* 父下标越界、自引用、成环 */
#define MIYURA_RIG_CODE_BAD_BONE_INDEX             404u
#define MIYURA_RIG_CODE_BAD_COLLIDER               405u
#define MIYURA_RIG_CODE_WRONG_STATE                406u
#define MIYURA_RIG_CODE_CHAIN_TOO_SHORT            407u
#define MIYURA_RIG_CODE_CHAIN_TOO_LONG             408u
#define MIYURA_RIG_CODE_TOO_MANY_CHAINS            409u
#define MIYURA_RIG_CODE_NO_PRESET                  410u
#define MIYURA_RIG_CODE_ZERO_LENGTH_SEGMENT        411u
#define MIYURA_RIG_CODE_CORE_REJECTED              412u
#define MIYURA_RIG_CODE_NON_FINITE_INPUT           413u
#define MIYURA_RIG_CODE_TOO_MANY_COLLISION_BONES   414u
#define MIYURA_RIG_CODE_BAD_FLAGS                  415u
#define MIYURA_RIG_CODE_NO_CHAINS                  416u  /* 构建：0 条可建链（原先报 EMPTY_VALUE）；对应状态 MIYURA_RIG_ERR_NO_CHAINS */
#define MIYURA_RIG_CODE_NON_UNIFORM_SCALE          417u  /* 骨架世界矩阵三轴缩放不等或存在明显剪切（建模期与帧级共用）；状态 ERR_INVALID_ARGUMENT */
/* 1.2：X4 第 2 版保持（预设 extensions.x4.geom_keep / vel_history）；状态 ERR_INVALID_ARGUMENT，chain_index 为发现序链 */
#define MIYURA_RIG_CODE_X4_KEEP_AMBIGUOUS_PLANE    418u  /* 保持开的链选中了多于 1 个 X4 绑定平面（kind 4） */
#define MIYURA_RIG_CODE_X4_KEEP_X7_CONFLICT        419u  /* geom_keep 与 X7 同在一条链（1.5 起：本库 X7 写第 2 版稀疏链表，不同链可共存） */
/* 1.3：角色资产读入与绑定；状态 ERR_INVALID_ARGUMENT。path 为资产内 JSON 指针，bone_name 为出错骨名 */
#define MIYURA_RIG_CODE_ASSET_NO_BINDING           420u  /* 缺 editor.miyura_rig（或其 format 比本库新） */
#define MIYURA_RIG_CODE_ASSET_BONE_NOT_FOUND       421u  /* 骨名在宿主骨架中找不到 */
#define MIYURA_RIG_CODE_ASSET_BONE_AMBIGUOUS       422u  /* 骨名在宿主骨架中重名 */
#define MIYURA_RIG_CODE_ASSET_TOPOLOGY_MISMATCH    423u  /* 主干骨不成父子链、外部父骨不是祖先、节点数 / 末端节点与 model 不符 */
#define MIYURA_RIG_CODE_ASSET_REST_MISMATCH        424u  /* 宿主静止几何与 model 偏差 >= rest_fail_m（chain_index / node_index 定位） */
#define MIYURA_RIG_CODE_BAD_CHAIN_REF              425u  /* [1.5 G10/G2] 链间引用无效：自指、重复、成环、越界、引用未参与构建的链、超上限 */
/* 帧级会话（MiyuraRigSession） */
#define MIYURA_RIG_CODE_UNSUPPORTED                500u
#define MIYURA_RIG_CODE_BAD_SESSION_CONFIG         501u
#define MIYURA_RIG_CODE_BAD_FRAME_INFO             502u
#define MIYURA_RIG_CODE_CACHE_MISS                 503u
#define MIYURA_RIG_CODE_TOPOLOGY_MISMATCH          504u
#define MIYURA_RIG_CODE_CORE_RUNTIME_ERROR         505u
#define MIYURA_RIG_CODE_SCALE_MISMATCH             506u  /* 本帧 arm_world 的均匀缩放与建模期声明值相对差 > 1e-3；状态 ERR_INVALID_ARGUMENT */
/* .miyura 文档格式层（1.3 起对外可见） */
#define MIYURA_RIG_CODE_DOC_KIND_MISMATCH          700u  /* 文档种类与期望不符 */
#define MIYURA_RIG_CODE_DOC_UNKNOWN_SCHEMA         701u
#define MIYURA_RIG_CODE_DOC_UNSUPPORTED_EXTENSION  705u  /* 扩展编号 / 版本不受支持（如 X11、X4 第 3 版） */
#define MIYURA_RIG_CODE_DOC_BOM_NOT_ALLOWED        706u
#define MIYURA_RIG_CODE_DOC_BAD_ARRAY_LENGTH       707u
#define MIYURA_RIG_CODE_DOC_BAD_HEX_FLOAT          708u
#define MIYURA_RIG_CODE_DOC_BAD_PARAMS_HEX         713u
#define MIYURA_RIG_CODE_DOC_BAD_COORDINATE_SYSTEM  714u
#define MIYURA_RIG_CODE_DOC_BAD_BONE_TABLE         715u
#define MIYURA_RIG_CODE_DOC_UNSUPPORTED_PROFILE    716u
#define MIYURA_RIG_CODE_DOC_MODEL_EXT_FIELD        717u  /* model 子树可选扩展键越界或含未登记位 */

/* MiyuraRigError.object_kind */
#define MIYURA_RIG_OBJECT_NONE          0u
#define MIYURA_RIG_OBJECT_DOCUMENT      1u
#define MIYURA_RIG_OBJECT_RULE          2u
#define MIYURA_RIG_OBJECT_PRESET        3u
#define MIYURA_RIG_OBJECT_NON_PHYSICAL  4u
#define MIYURA_RIG_OBJECT_BONE          5u
#define MIYURA_RIG_OBJECT_CHAIN         6u
#define MIYURA_RIG_OBJECT_NODE          7u
#define MIYURA_RIG_OBJECT_COLLIDER      8u
#define MIYURA_RIG_OBJECT_MODEL         9u
#define MIYURA_RIG_OBJECT_CONVENTION    10u
#define MIYURA_RIG_OBJECT_SESSION       11u
#define MIYURA_RIG_OBJECT_FRAME         12u

/* ====================================================================== 枚举 */
/* 模式种类 / 侧 */
#define MIYURA_RIG_PATTERN_WILDCARD  0u
#define MIYURA_RIG_PATTERN_TOKEN     1u
#define MIYURA_RIG_SIDE_NONE   0u
#define MIYURA_RIG_SIDE_LEFT   1u
#define MIYURA_RIG_SIDE_RIGHT  2u

/* miyura_rig_get_rule_text 的 field */
#define MIYURA_RIG_RULE_TEXT_NAME          1u  /* 规则名 */
#define MIYURA_RIG_RULE_TEXT_PRESET        2u  /* 规则引用的预设名 */
#define MIYURA_RIG_RULE_TEXT_PATTERN       3u  /* 第 item_index 个匹配模式原文 */
#define MIYURA_RIG_RULE_TEXT_EXCLUDE       4u  /* 第 item_index 个排除模式原文 */
#define MIYURA_RIG_RULE_TEXT_NON_PHYSICAL  5u  /* 第 item_index 个“非物理骨”模式原文（rule_index 忽略） */

/* miyura_rig_get_preset_text 的 field */
#define MIYURA_RIG_PRESET_TEXT_NAME  1u
#define MIYURA_RIG_PRESET_TEXT_NOTE  2u

/* 逐节点曲线编号（miyura_rig_sample_curve 的 curve_id） */
#define MIYURA_RIG_CURVE_COLLISION_RADIUS         0u
#define MIYURA_RIG_CURVE_WEIGHT                   1u
#define MIYURA_RIG_CURVE_INERTIA_CANCEL           2u
#define MIYURA_RIG_CURVE_HINGE_MIN_0              3u
#define MIYURA_RIG_CURVE_HINGE_MIN_1              4u
#define MIYURA_RIG_CURVE_HINGE_MAX_0              5u
#define MIYURA_RIG_CURVE_HINGE_MAX_1              6u
#define MIYURA_RIG_CURVE_DIRECTIONAL_FORCE_MAG    7u
#define MIYURA_RIG_CURVE_DIRECTIONAL_FORCE_SCALE  8u
#define MIYURA_RIG_CURVE_COUNT                    9u

#define MIYURA_RIG_MAX_CURVE_NODES  512u

/* ====================================================================== 类型 */
typedef struct MiyuraRigContext MiyuraRigContext;  /* 建模期句柄 */
typedef struct MiyuraRigSession MiyuraRigSession;  /* 帧级句柄 */

typedef struct MiyuraRigVersionInfo {
    uint32_t    struct_size;   /* 偏移 0 */
    uint32_t    abi_major;
    uint32_t    abi_minor;
    uint32_t    reserved0;
    const char* build_id;      /* 静态字符串，永不为 NULL */
} MiyuraRigVersionInfo;

/* 错误定位。成功时整个记录清零（struct_size 保留）。 */
typedef struct MiyuraRigError {
    uint32_t    struct_size;   /* 偏移 0 */
    uint32_t    code;          /* MIYURA_RIG_CODE_* */
    uint32_t    object_kind;   /* MIYURA_RIG_OBJECT_* */
    int32_t     object_index;  /* 规则 / 预设下标；无则 -1 */
    uint64_t    byte_offset;   /* JSON 文本中的字节偏移 */
    uint32_t    line;          /* 1 起始；0 表示无 */
    uint32_t    column;        /* 1 起始，按字节 */
    uint32_t    path_length;   /* JSON 指针完整字节长度（path 被截断时大于缓冲） */
    uint32_t    reserved0;     /* 核心拒绝（CODE_CORE_REJECTED）时为核心 MiyuraErrorDetail.field_code（扩展内部字段为 (id<<16)|local）；否则 0 */
    const char* message;       /* 静态英文说明，永不为 NULL */
    int64_t     frame_index;   /* 帧级调用的出错帧号；建模期恒为 -1 */
    char        path[256];     /* JSON 指针（RFC 6901），NUL 结尾，超长截断 */
    /* 以下字段为建模期追加：无则 -1 / 0 / 空串。 */
    int32_t     chain_index;   /* 链下标（链发现序，与 miyura_rig_get_chain_info 一致） */
    int32_t     node_index;    /* 链内节点下标 */
    int32_t     bone_index;    /* 骨架中的骨骼下标 */
    int32_t     core_status;   /* CODE_CORE_REJECTED 时核心返回的 MiyuraStatus */
    char        bone_name[64]; /* 能定位到骨骼时的名字（UTF-8，NUL 结尾，超长截断） */
} MiyuraRigError;

typedef struct MiyuraRigCounts {
    uint32_t struct_size;      /* 偏移 0 */
    uint32_t rule_count;
    uint32_t non_physical_count;
    uint32_t preset_count;
} MiyuraRigCounts;

typedef struct MiyuraRigRuleInfo {
    uint32_t struct_size;      /* 偏移 0 */
    uint32_t pattern_count;
    uint32_t exclude_count;
    uint32_t reserved0;
} MiyuraRigRuleInfo;

/* 名字分组结果。matched = 0 表示“未分组”。 */
typedef struct MiyuraRigClassifyResult {
    uint32_t struct_size;            /* 偏移 0 */
    uint32_t matched;                /* 0/1：是否命中某条规则 */
    int32_t  rule_index;             /* 命中的规则；否则 -1 */
    int32_t  pattern_index;          /* 该规则中命中的 patterns 下标；否则 -1 */
    uint32_t pattern_kind;           /* MIYURA_RIG_PATTERN_* */
    uint32_t side;                   /* MIYURA_RIG_SIDE_* */
    uint32_t side_conflict;          /* 0/1：同时出现左右标记 */
    int32_t  preset_index;           /* 规则引用的预设在已载入预设中的下标；未载入或无则 -1 */
    uint32_t non_physical;           /* 0/1：命中“非物理骨”模式 */
    int32_t  non_physical_pattern;   /* 命中的 non_physical 下标；否则 -1 */
    uint32_t non_physical_kind;      /* MIYURA_RIG_PATTERN_* */
    uint32_t token_count;            /* 归一化后的词元数（不含侧标记） */
} MiyuraRigClassifyResult;

/* 风 / 湍流参数（纯值） */
typedef struct MiyuraRigWindParams {
    uint32_t struct_size;      /* 偏移 0 */
    uint32_t reserved0;
    uint64_t seed;
    float    frequency;        /* >= 0，每帧前进的噪声格点数 */
    float    amplitude;        /* >= 0 */
    float    sync;             /* [0,1]，各链相位相关程度：1 = 全部同相 */
    uint32_t reserved1;
} MiyuraRigWindParams;

/* 预设的链级参数 */
typedef struct MiyuraRigPresetInfo {
    uint32_t struct_size;      /* 偏移 0 */
    uint32_t collision_mode;
    float    gravity;
    float    stiffness;
    float    air_resistance;
    float    wetness;
    float    wind_coeff;
    float    chain_friction;
    float    move_cancel;
    uint32_t has_wind;         /* 0/1：预设是否带风参数 */
    MiyuraRigWindParams wind;  /* has_wind = 0 时为默认值（振幅 0、同步率 1） */
} MiyuraRigPresetInfo;

/* ====================================================================== 入口 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_query_version(MiyuraRigVersionInfo* out);

MIYURA_RIG_API MiyuraRigStatus miyura_rig_create(MiyuraRigContext** out_ctx);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_destroy(MiyuraRigContext* ctx);  /* NULL 返回 OK */

/* 载入规则表 / 预设（UTF-8 JSON 字节串）。全有或全无：失败时上下文保持原状。
 * err 可为 NULL；非 NULL 时 struct_size 须不小于 sizeof(MiyuraRigError)。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_rules(MiyuraRigContext* ctx, const char* json, size_t json_len,
                                                      MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_presets(MiyuraRigContext* ctx, const char* json, size_t json_len,
                                                        MiyuraRigError* err);

MIYURA_RIG_API MiyuraRigStatus miyura_rig_query_counts(const MiyuraRigContext* ctx, MiyuraRigCounts* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_rule_info(const MiyuraRigContext* ctx, uint32_t rule_index,
                                                         MiyuraRigRuleInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_rule_text(const MiyuraRigContext* ctx, uint32_t rule_index,
                                                         uint32_t field, uint32_t item_index,
                                                         char* buf, size_t buf_cap, size_t* needed);

/* 名字归一化 + 规则分组 + 非物理骨判定。name 为 UTF-8（非法字节按 U+FFFD 处理，不报错）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_classify_name(const MiyuraRigContext* ctx, const char* name,
                                                         size_t name_len, MiyuraRigClassifyResult* out);

MIYURA_RIG_API MiyuraRigStatus miyura_rig_find_preset(const MiyuraRigContext* ctx, const char* name,
                                                       size_t name_len, int32_t* out_index);  /* 找不到：NOT_FOUND，*out = -1 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_info(const MiyuraRigContext* ctx, uint32_t preset_index,
                                                           MiyuraRigPresetInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_text(const MiyuraRigContext* ctx, uint32_t preset_index,
                                                           uint32_t field, char* buf, size_t buf_cap, size_t* needed);

/* 曲线采样：对节点总数 node_count（含根节点，1..512）输出 out[0..node_count-1]。
 * segment_lengths 为 NULL：按节点序号 t_i = i/(node_count-1)（node_count = 1 时 t_0 = 0）；
 * 否则按静止弧长，数组长 node_count-1（节点 j 到 j+1 的骨长，有限且 >= 0，总长须 > 0）。
 * 非根节点取 out[1..]。err 可为 NULL。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_sample_curve(const MiyuraRigContext* ctx, uint32_t preset_index,
                                                        uint32_t curve_id, uint32_t node_count,
                                                        const float* segment_lengths, float* out,
                                                        MiyuraRigError* err);

/* 批量风采样（纯函数，不需要上下文）。
 * base_wind_xyz: [n_frames][3] 每帧基础风；out: [n_frames][n_chains][3]；帧号 = first_frame + 帧序。
 * first_frame + n_frames - 1 不得超过 2^24；频率与帧号的乘积加相位偏移须小于 2^23。
 * 先校验全部输入，失败时不写 out。调用内不分配内存。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_sample_wind(const MiyuraRigWindParams* params,
                                                       const float* base_wind_xyz, uint32_t n_chains,
                                                       uint32_t first_frame, uint32_t n_frames, float* out,
                                                       MiyuraRigError* err);


/* ====================================================================== 建模期：宿主约定、骨架、链、碰撞体、模型 */
/* 流程：set_host_convention -> load_skeleton -> [suggest_candidates ->] set_candidates ->
 * discover_chains -> group_chains -> [set_collider_prims -> select_colliders -> run_preflight ->] build_model。
 * 任何前置阶段被重新调用，其后的阶段结果全部作废（再调用后续入口返回 ERR_WRONG_STATE）。
 * 数组入口一律“先传 out = NULL 查询 needed 元素数，再分配”。
 * 凡是以数组形式传入的元素类型（MiyuraRigBoneEntry、MiyuraRigCandidate、MiyuraRigColliderPrim）都是不带 struct_size
 * 的纯值类型（同核心），扩展靠在父结构体尾部追加新数组。 */

/* 宿主约定：MiyuraRigHostConvention.matrix_order / element_type / quat_order / bone_axis / output_rotation_ref */
#define MIYURA_RIG_MATRIX_ROW_MAJOR     0u  /* 元素 (r,c) 在 4r+c（平移列在下标 3、7、11） */
#define MIYURA_RIG_MATRIX_COLUMN_MAJOR  1u  /* 元素 (r,c) 在 4c+r（平移在下标 12、13、14；行向量约定的行主序等价于此） */
#define MIYURA_RIG_ELEMENT_FLOAT32      0u
#define MIYURA_RIG_ELEMENT_FLOAT64      1u
#define MIYURA_RIG_QUAT_WXYZ            0u
#define MIYURA_RIG_QUAT_XYZW            1u
#define MIYURA_RIG_AXIS_PLUS_X   0u   /* bone_axis：骨段沿宿主骨骼局部的哪根轴（头指向尾） */
#define MIYURA_RIG_AXIS_MINUS_X  1u
#define MIYURA_RIG_AXIS_PLUS_Y   2u
#define MIYURA_RIG_AXIS_MINUS_Y  3u
#define MIYURA_RIG_AXIS_PLUS_Z   4u
#define MIYURA_RIG_AXIS_MINUS_Z  5u
#define MIYURA_RIG_OUTPUT_REL_PARENT_POSE  0u  /* 输出旋转相对父骨当前姿态（UE / Unity / Godot） */
#define MIYURA_RIG_OUTPUT_REL_OWN_REST     1u  /* 输出旋转相对本骨静止姿态（Blender pose basis） */
#define MIYURA_RIG_HOST_FLAG_NO_ORTHONORMALIZE  1u  /* 宿主保证矩阵已是刚体：跳过去缩放正交化（仍检查有限性与底行） */

/* 宿主约定。axis_map 为 3x3 行主序有符号置换矩阵 S：权威向量 = S * 宿主向量；左手宿主 det(S) = -1。
 * 位置的变换：p_core = unit_scale * S * (p_host - reference_origin)；矩阵取双侧共轭 T' = S T S^-1。
 * 全部在 double 下做，最后单次舍入到 float。 */
typedef struct MiyuraRigHostConvention {
    uint32_t struct_size;          /* 偏移 0 */
    uint32_t matrix_order;
    uint32_t element_type;
    uint32_t quat_order;
    uint32_t bone_axis;
    uint32_t output_rotation_ref;
    uint32_t flags;
    uint32_t reserved0;
    double   axis_map[9];
    double   unit_scale;           /* 宿主长度 * unit_scale = 米；有限且 > 0 */
    double   reference_origin[3];  /* 宿主空间中的参考原点 */
} MiyuraRigHostConvention;

#define MIYURA_RIG_BONE_HAS_ANIMATION    1u  /* 本段动作里有动画 */
#define MIYURA_RIG_BONE_HAS_CONSTRAINT   2u  /* 有约束或驱动器 */
#define MIYURA_RIG_BONE_IS_DEFORM        4u  /* 变形骨（仅记录，不参与启发式） */
#define MIYURA_RIG_BONE_IS_END           8u  /* 宿主标记的末端 / 零长度骨 */
#define MIYURA_RIG_BONE_NONE             0xFFFFFFFFu

typedef struct MiyuraRigBoneEntry {
    const char* name;      /* UTF-8，不要求 NUL 结尾 */
    size_t      name_len;
    int32_t     parent;    /* 父骨下标；-1 为根。不要求父骨排在前面（库自己做拓扑排序并检查成环） */
    uint32_t    flags;     /* MIYURA_RIG_BONE_* */
} MiyuraRigBoneEntry;

/* 骨架（宿主空间）。rest_matrices：[bone_count x 16]，head_positions / tail_positions：[bone_count x 3]，
 * 元素类型与存储顺序按宿主约定（位置数组不受矩阵存储顺序影响）。矩阵与位置应在同一空间（与之后帧输入一致）。 */
typedef struct MiyuraRigSkeletonDesc {
    uint32_t                  struct_size;   /* 偏移 0 */
    uint32_t                  bone_count;
    const MiyuraRigBoneEntry* bones;
    const void*               rest_matrices;
    const void*               head_positions;
    const void*               tail_positions;
} MiyuraRigSkeletonDesc;

typedef struct MiyuraRigSkeletonDiag {
    uint32_t struct_size;            /* 偏移 0 */
    uint32_t bone_count;
    uint32_t axis_mismatch_count;    /* 静止矩阵的 bone_axis 轴与 头->尾 不平行（夹角余弦 < 0.99）的非零长度骨骼数 */
    int32_t  first_axis_mismatch;    /* 无则 -1 */
    uint32_t head_mismatch_count;    /* 静止矩阵平移与头位置相差 > 1e-4 m 的骨骼数 */
    int32_t  first_head_mismatch;
    uint32_t zero_length_count;      /* 头尾距离 < 1e-4 m 的骨骼数 */
    uint32_t reserved0;
} MiyuraRigSkeletonDiag;

/* 物理候选 */
#define MIYURA_RIG_GROUP_UNSPECIFIED  0xFFFFFFFFu
typedef struct MiyuraRigCandidate {
    uint32_t bone;
    uint32_t group;         /* 碰撞组 0..15 或 UNSPECIFIED（来自 PMX 刚体等） */
    uint32_t ignore_mask;   /* 16 位不碰撞掩码；group = UNSPECIFIED 时忽略 */
    uint32_t reserved0;
} MiyuraRigCandidate;

/* 启发式建议（每根骨骼一条）：suggested = 1 表示建议作为物理候选；reason 说明判定依据 */
#define MIYURA_RIG_SUGGEST_REASON_OK               0u  /* 无动画、无约束、非零长度，且不命中“非物理骨”模式 */
#define MIYURA_RIG_SUGGEST_REASON_HAS_ANIMATION    1u
#define MIYURA_RIG_SUGGEST_REASON_HAS_CONSTRAINT   2u
#define MIYURA_RIG_SUGGEST_REASON_ZERO_LENGTH      3u  /* 头尾距离 < 1e-4 m */
#define MIYURA_RIG_SUGGEST_REASON_NON_PHYSICAL     4u  /* 命中规则表的“非物理骨”模式（pattern 为其下标） */
#define MIYURA_RIG_SUGGEST_REASON_END_FLAG         5u
typedef struct MiyuraRigSuggestion {
    uint32_t struct_size;   /* 偏移 0 */
    uint32_t suggested;
    uint32_t reason;
    int32_t  pattern;       /* NON_PHYSICAL 时命中的 non_physical 下标；否则 -1 */
} MiyuraRigSuggestion;

/* 链发现与分组 */
#define MIYURA_RIG_SKIP_NONE          0u
#define MIYURA_RIG_SKIP_TOO_SHORT     1u  /* 节点数 < 2 */
#define MIYURA_RIG_SKIP_TOO_LONG      2u  /* 节点数 > 512 */
#define MIYURA_RIG_SKIP_ZERO_SEGMENT  3u  /* 相邻节点重合 */
#define MIYURA_RIG_SKIP_NO_PRESET     4u  /* 没有可用预设（未命中规则、预设不存在，且无手工指定） */
#define MIYURA_RIG_SKIP_USER          5u  /* 用户通过 miyura_rig_set_chain_preset(-1) 排除 */
#define MIYURA_RIG_GROUP_SOURCE_NONE     0u
#define MIYURA_RIG_GROUP_SOURCE_ROOT     1u  /* 链的根骨命中 */
#define MIYURA_RIG_GROUP_SOURCE_ANCHOR   2u  /* 根骨未命中，锚点骨命中 */
#define MIYURA_RIG_GROUP_SOURCE_USER     3u  /* 手工指定预设 / 改绑到某个分组 */
#define MIYURA_RIG_GROUP_SOURCE_TOPOLOGY 4u  /* 按拓扑发现：名字一条规则都不命中，但挂在躯干 / 头部之下且整棵子树无动画、无约束，归入默认预设 */
#define MIYURA_RIG_GROUP_SOURCE_MANUAL   5u  /* 手动加入的链，名字不命中任何规则，归入默认预设 */
#define MIYURA_RIG_CHAIN_FLAG_MANUAL_ADDED  1u  /* 链的根骨由 miyura_rig_manual_add_chain_root 指定 */
#define MIYURA_RIG_CHAIN_FLAG_PHYSICS_RIG   2u  /* 链由物理刚体拓扑（PMX 模式）发现；名字不命中任何规则时归入默认预设 */
#define MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED       4u  /* 链内各刚体的碰撞组 / 掩码不一致；掩码取节点 2..N-1 刚体掩码的并集，根刚体屏蔽者只对节点 >= 2 生效（T4） */
#define MIYURA_RIG_CHAIN_FLAG_COLLISION_DISABLED 8u  /* 1.4：该链被用户显式关闭全部碰撞（主碰撞体 / X4 / X9） */
typedef struct MiyuraRigChainInfo {
    uint32_t struct_size;      /* 偏移 0 */
    uint32_t bone_count;       /* 主干骨骼数 */
    int32_t  root_bone;
    int32_t  anchor_bone;      /* 最近的非候选祖先；无则 -1 */
    int32_t  parent_chain;     /* 挂靠的上游链（链发现序）；外部父链为 -1 */
    int32_t  parent_node;      /* 挂靠的上游节点（= 上游链里被挂靠骨骼在主干中的位置）；无则 -1 */
    int32_t  parent_bone;      /* 根骨的父骨（外部父骨，或上游链上被挂靠的骨骼）；无则 -1 */
    uint32_t skip_reason;      /* MIYURA_RIG_SKIP_*；0 = 可构建 */
    uint32_t group_source;     /* MIYURA_RIG_GROUP_SOURCE_* */
    int32_t  rule_index;       /* 命中的规则；无则 -1 */
    int32_t  pattern_index;
    uint32_t pattern_kind;
    int32_t  preset_index;     /* 生效的预设；无则 -1 */
    uint32_t side;             /* MIYURA_RIG_SIDE_*（取自命中分组所用的骨骼名） */
    uint32_t side_conflict;
    uint32_t node_count;       /* 默认构建下的节点数（含尾端节点） */
    int32_t  model_chain;      /* 构建后在模型里的链下标；未构建或被跳过为 -1 */
    uint32_t flags;            /* MIYURA_RIG_CHAIN_FLAG_* */
} MiyuraRigChainInfo;

/* 碰撞体原语（宿主局部空间；来自 PMX 刚体、VRM collider 或手工指定）。
 * shape 取值同核心：1 球、2 胶囊、3 无限平面、4 椭球、5 包围盒。
 *   球：point_a 为球心；胶囊 / 椭球：point_a 在 bone_a 局部，point_b 在 bone_b 局部；
 *   平面：point_a 为平面上一点，point_b 为法向（库会归一化，零向量报错）；
 *   包围盒：point_a / point_b 为 bone_a 局部的最小 / 最大角点（宿主轴变换后库自行重排大小）。
 * 位置按 unit_scale * S 变换（局部坐标，不减原点），半径乘 unit_scale。 */
#define MIYURA_RIG_SHAPE_SPHERE     1u
#define MIYURA_RIG_SHAPE_CAPSULE    2u
#define MIYURA_RIG_SHAPE_PLANE      3u
#define MIYURA_RIG_SHAPE_ELLIPSOID  4u
#define MIYURA_RIG_SHAPE_BOX        5u
#define MIYURA_RIG_COLLIDER_SOURCE_USER     0u
#define MIYURA_RIG_COLLIDER_SOURCE_PMX      1u
#define MIYURA_RIG_COLLIDER_SOURCE_VRM      2u
typedef struct MiyuraRigColliderPrim {
    uint32_t shape;
    uint32_t bone_a;
    uint32_t bone_b;        /* 仅胶囊 / 椭球使用；其余形状忽略 */
    uint32_t group;         /* 0..15 或 MIYURA_RIG_GROUP_UNSPECIFIED */
    uint32_t ignore_mask;   /* 16 位；group = UNSPECIFIED 时忽略 */
    uint32_t source;        /* MIYURA_RIG_COLLIDER_SOURCE_*，仅记录 */
    double   radius;
    double   point_a[3];
    double   point_b[3];
} MiyuraRigColliderPrim;

/* 按链选择。flags： */
#define MIYURA_RIG_SELECT_IGNORE_MASKS     1u  /* 用户明确选择忽略碰撞组 / 掩码（库自己从不放宽） */
#define MIYURA_RIG_SELECT_EXCLUDE_ANCHOR   2u  /* 排除所附骨骼是本链锚点的原语 */
#define MIYURA_RIG_SELECT_KEEP_OWN_BONES   4u  /* 不排除所附骨骼属于本链的原语（默认排除） */
#define MIYURA_RIG_SELECT_BIDIRECTIONAL    8u  /* 同时应用碰撞体自身的 ignore_mask 对链所在组的过滤（默认只用链的掩码） */
typedef struct MiyuraRigSelectOptions {
    uint32_t struct_size;   /* 偏移 0 */
    uint32_t flags;
} MiyuraRigSelectOptions;

#define MIYURA_RIG_SEL_KEPT             0u
#define MIYURA_RIG_SEL_DROP_MASK        1u  /* 链的不碰撞掩码包含该原语的组 */
#define MIYURA_RIG_SEL_DROP_OWN_BONE    2u
#define MIYURA_RIG_SEL_DROP_ANCHOR      3u
#define MIYURA_RIG_SEL_DROP_TRUNCATED   4u  /* 超过每链 63 个，按表面距离升序截断 */
#define MIYURA_RIG_SEL_DROP_PREFLIGHT   5u  /* 预检自动排除（MIYURA_RIG_PREFLIGHT_AUTO_EXCLUDE） */
#define MIYURA_RIG_SEL_DROP_DISABLED    6u  /* 1.4：该链被用户显式关闭碰撞（miyura_rig_set_chain_collision_enabled(..., 0)） */
typedef struct MiyuraRigSelectionInfo {
    uint32_t struct_size;        /* 偏移 0 */
    uint32_t entry_count;        /* = 原语总数 */
    uint32_t kept;
    uint32_t dropped_mask;
    uint32_t dropped_own_bone;
    uint32_t dropped_anchor;
    uint32_t dropped_truncated;
    uint32_t dropped_preflight;
    uint32_t empty_after_filter; /* 0/1：过滤（掩码 / 自身 / 锚点）后为空——如实报告，库不放宽 */
    uint32_t reserved0;
} MiyuraRigSelectionInfo;
typedef struct MiyuraRigSelectionEntry {
    uint32_t collider;           /* 原语下标 */
    uint32_t status;             /* MIYURA_RIG_SEL_* */
    float    distance;           /* 到链静止节点 1..N-1 的最小表面距离（米，可为负） */
    uint32_t reserved0;
} MiyuraRigSelectionEntry;

#define MIYURA_RIG_PREFLIGHT_AUTO_EXCLUDE  1u  /* 自动把发生穿插的原语从该链的选择里排除；默认只报告 */
typedef struct MiyuraRigPreflightEntry {
    uint32_t chain;              /* 链发现序 */
    uint32_t node;               /* 链内节点 1..N-1 */
    uint32_t collider;           /* 原语下标 */
    float    depth;              /* 穿插深度（米，> 0） */
} MiyuraRigPreflightEntry;

/* 模型构建。flags： */
#define MIYURA_RIG_BUILD_SAMPLE_BY_ARC_LENGTH  1u  /* 曲线按静止弧长采样（默认按节点序号） */
#define MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST  2u  /* 把铰链限位放宽到包含静止角（默认只报告，不改限位） */
#define MIYURA_RIG_BUILD_TERMINAL_LAST_BONE    4u  /* 末骨用终端骨骼表达（节点数 = 骨数）；骨数 < 2 时退回尾端节点 */
#define MIYURA_RIG_BUILD_HINGE_RELATIVE_TO_REST 8u /* 铰链限位按“静止角 + 预设限位”取（以静止姿态为中心，截到 [-pi, pi]）；已为默认：标志仍被接受，但不再改变行为；与 EXPAND 同给时以静止为中心优先 */
#define MIYURA_RIG_BUILD_DISABLE_AUTO_X9       32u  /* 完全关闭自动 X9（PMX 与 FBX / VRM 一致；含 C4 / C5 注入；预设显式写的 extensions.x9 照常生效） */
#define MIYURA_RIG_BUILD_NO_POST_P3_STATIC     64u  /* 调试：自动 X9 不注入 C4 POST_P3_STATIC 链标志 */
#define MIYURA_RIG_BUILD_NO_X9_SHELL          128u  /* 调试：自动 X9 不注入 C5 X9_SHELL_OUTWARD 链标志 */
#define MIYURA_RIG_BUILD_PMX_STRICT_X9_MASK    16u /* PMX 模式严格尊重作者刚体禁撞掩码，不自动补齐外层发/丝带与闭合裙环的 X9 互撞（兜底开关） */
#define MIYURA_RIG_BUILD_C3_REPORT_ONLY       256u /* 调试：C3 稳定域筛查只报告、不钳位（见 miyura_rig_get_c3_screen；512u 预留） */
/* 1.1：对全部构建出的链在链标志上按位或核心位 4 / 位 5；默认关闭，不改自动 X9 与 C1–C5 的判定。
 * 按链单独开关走 .miyura 资产 model 子树的链 flags 键。
 * 预设顶层可选键 "build_hinge_yield": 0（默认 1）令 1024u 不叠到该预设的链（其余位照常）。 */
#define MIYURA_RIG_BUILD_HINGE_YIELD         1024u /* 核心 MIYURA_CHAIN_FLAG_HINGE_YIELD */
#define MIYURA_RIG_BUILD_SEG_CAPSULE_DIMLESS 2048u /* 核心 MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS */
/* 1.5：调试位。默认对 collision_mode == 2 的链、保留的非平面主碰撞体在“根点嵌入（min_node == 1）且节点 1 不嵌入”时
 * 自动置核心 MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT，闭合裙环的四条件场景同时置 min_node = 1；置本位则不写 ROOT_EXIT 位（min_node 不变），供回归对照。
 * 预设顶层可选键 "auto_root_exit": 0（默认 1）令该预设的链不自动置位。
 * 4096u：见下。 */
#define MIYURA_RIG_BUILD_DISABLE_AUTO_ROOT_EXIT 8192u
/* 1.5（K2）：对全部构建出的链按位或核心 MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP（需核心 ABI 1.3）。
 * 宿主开会话地面时宜与 MIYURA_RIG_BUILD_HINGE_YIELD 同置；默认关闭（输出与不置逐位相同）。 */
#define MIYURA_RIG_BUILD_GROUND_FINAL_CLAMP    4096u
/* 1.5（K6 /）：对有 X4 保持记录的链按蒙皮自动推导节点椭圆截面（X4 第 3 版）；默认关闭。
 * 需先经 miyura_rig_set_mesh_skin 提供蒙皮；预设显式写的 section_ax / section_az 优先。 */
#define MIYURA_RIG_BUILD_AUTO_X4_SECTION      16384u
typedef struct MiyuraRigBuildOptions {
    uint32_t struct_size;   /* 偏移 0 */
    uint32_t flags;
    /* C3 稳定域筛查所用的步长 h_s（参考帧数）。struct_size < 12（旧布局）或本字段为 0 / 非有限 / 负时取 1.0。 */
    float    c3_screen_h;   /* 偏移 8 */
    /* 1.5：核心行为档案。struct_size < 16（旧布局）或 0 取档案 1；2 = 档案 2（P2，链 retention_k 取预设
     * "retention_k"，须为 1..256，否则 CODE_OUT_OF_RANGE）；其余值 CODE_BAD_ENUM。档案 1 时预设 retention_k 不写入核心。 */
    uint32_t profile_version; /* 偏移 12 */
} MiyuraRigBuildOptions;

typedef struct MiyuraRigModelCounts {
    uint32_t struct_size;            /* 偏移 0 */
    uint32_t bone_count;
    uint32_t candidate_count;
    uint32_t collider_count;
    uint32_t chain_count;            /* 发现的链数 */
    uint32_t built_chain_count;      /* 模型里的链数（M） */
    uint32_t skipped_chain_count;
    uint32_t total_nodes;            /* 模型总节点数（扁平数组长度） */
    uint32_t total_terminals;
    uint32_t external_parent_count;  /* M_ext */
    uint32_t collision_bone_count;
    uint32_t output_bone_count;      /* 输出槽位数 */
    uint32_t preflight_overlap_count;
    uint32_t hinge_violation_count;  /* 静止角超出预设铰链限位的（节点, 轴）数（见 miyura_rig_get_hinge_violations） */
    uint32_t stage_flags;            /* 已完成阶段位：1 约定 2 骨架 4 候选 8 链 16 分组 32 碰撞体 64 选择 128 预检 256 模型 */
    uint32_t x9_skipped_pair_limit;  /* 1 = X9 自动互撞因骨段对数超过 10 万上限而被整体跳过（构建后有效；原 reserved0，布局不变） */
    /* 以下 4 项为尾部追加（偏移 64..79）；调用方 struct_size = 64（旧布局）时只回填前 64 字节 */
    uint32_t c3_clamped_node_count;    /* 建链时被 C3 稳定域钳位（X1 倍乘被改写）的节点数；REPORT_ONLY 时恒为 0 */
    uint32_t c3_near_neutral_count;    /* 被判为 NEAR_NEUTRAL 的节点数（只报告、不钳位） */
    uint32_t c3_screened_node_count;   /* 参与筛查的节点数（PASSIVE_STIFF 链、链刚度 > 0、k_i > 0） */
    uint32_t c3_skipped_node_count;    /* 未筛查的非根节点数（非 PASSIVE_STIFF 链、链刚度 = 0、k_i = 0 或 D 非法） */
} MiyuraRigModelCounts;

/* 模型里每条链在各扁平数组里的位置（会话层用） */
typedef struct MiyuraRigChainLayout {
    uint32_t src_chain;        /* 链发现序 */
    uint32_t node_count;
    uint32_t first_flat_node;  /* 节点输出数组里的起点 */
    uint32_t first_rest_pose;  /* 静止姿态表里的起点（以“节点”为单位，每链 node_count-1 个） */
    int32_t  external_index;   /* 外部父变换紧凑数组下标；子链 -1 */
    int32_t  terminal_index;   /* 终端输出数组下标；无终端 -1 */
    uint32_t first_out_slot;   /* 该链第一个输出槽位 */
    uint32_t out_slot_count;
} MiyuraRigChainLayout;

/* 输出槽位：本库驱动的一根骨骼。骨骼世界姿态 = 节点矩阵(flat_node) * node_to_bone（权威空间，行主序 float[16]）。
 * node_to_bone = inverse(静止时的节点帧) * 静止骨骼矩阵（节点帧为 +X 骨段、静止骨骼矩阵为宿主骨骼轴约定），
 * 在静止姿态下精确还原骨骼，运行时把节点帧换回骨骼帧。 */
typedef struct MiyuraRigOutputSlot {
    uint32_t bone;             /* 骨架里的骨骼下标 */
    uint32_t model_chain;
    uint32_t node;
    uint32_t flat_node;
    float    node_to_bone[16];
} MiyuraRigOutputSlot;

/* C3（PASSIVE_STIFF）单段闭环稳定域筛查。逐节点（X1 作用之后的有效值）：
 *   D = w - (w - 1) * eta；k = clamp(K_i / D, 0, 1)；d = ((1 - r_wet) * F_i + F_i) / D；B = (1 - k) * (1 - d)
 *   J = [[1 - h k, h B], [-k, B]]，稳定域 |B| < 1、0 < h k < 2 (1 + B)，余量 0.02。
 * 条目按（发现序链、节点）升序，每个被筛查的节点一条。 */
#define MIYURA_RIG_C3_NEG_B         1u  /* B < -(1 - 0.02)：振荡放大一侧，已钳位（REPORT_ONLY 除外） */
#define MIYURA_RIG_C3_HK_UPPER      2u  /* h_s * k > 2 (1 + B) - 0.02：已钳位（REPORT_ONLY 除外） */
#define MIYURA_RIG_C3_NEAR_NEUTRAL  4u  /* B > 1 - 0.02，或 0 < h_s * k < 0.02：中性模一侧，只报告 */
#define MIYURA_RIG_C3_CLAMPED       8u  /* 本节点的 X1 倍乘已被改写 */
#define MIYURA_RIG_C3_K0_PATH      16u  /* k_i = 0（链刚度为 0 或 K_i = 0）：J = [[1, hB], [0, B]]，只判 NEG_B、只压 s_d；margin_hk* 记 FLT_MAX */
typedef struct MiyuraRigC3ScreenEntry {
    uint32_t chain;            /* 链发现序 */
    uint32_t node;             /* 1..N-1 */
    uint32_t flags;            /* 钳位前按 h_s 判定的类别位，外加 CLAMPED */
    uint32_t flags_h2;         /* 钳位前按 h = 2（30 fps、不分子步）判定的类别位 */
    float    D;
    float    h_screen;         /* 本次筛查使用的 h_s */
    float    k, d, B;          /* 钳位前 */
    float    margin_b;         /* B - (-(1 - 0.02))，< 0 即 NEG_B */
    float    margin_hk;        /* (2 (1 + B) - 0.02) - h_s * k，< 0 即 HK_UPPER */
    float    margin_hk_h2;     /* 同上，h = 2（margin_b 与 h 无关） */
    float    k_after, d_after, B_after;  /* 钳位后（未钳位时等于钳位前） */
    float    margin_b_after, margin_hk_after;
    float    scale_k, scale_d; /* 钳位后最终 X1 刚度 / 阻尼倍乘（未改写时为原值） */
} MiyuraRigC3ScreenEntry;

typedef struct MiyuraRigHingeViolation {
    uint32_t chain;            /* 链发现序 */
    uint32_t node;             /* 1..N-1 */
    uint32_t axis;             /* 0 或 1：铰链角下标 */
    uint32_t reserved0;
    float    rest_angle;
    float    limit_min;
    float    limit_max;
    uint32_t widened;          /* 0/1：已按 EXPAND_HINGE_TO_REST 放宽 */
} MiyuraRigHingeViolation;

/* 前向声明核心类型：本库头文件不包含核心头，宿主在需要时自行包含 miyura/miyura.h */
struct MiyuraModelDesc;
struct MiyuraChainDescEx;

/* ---- 宿主约定与转换 ---- */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_host_convention(MiyuraRigContext* ctx, const MiyuraRigHostConvention* conv,
                                                               MiyuraRigError* err);
/* 建模期骨架对象的世界矩阵 arm_world（16 个元素，按当前宿主约定的 matrix_order / element_type 解析）。
 * arm_world = NULL 清除并恢复默认（armature_scale = 1，清除派生向上轴）。
 * 校验（与帧级 INPUT_SPACE_ARMATURE 的 arm_world 共用同一套 3x3 判据）：非有限或底行不是 (0,0,0,1) -> CODE_BAD_MATRIX；
 * 任一列模长 <= 1e-12 或行列式 <= 0（退化、零缩放、镜像）-> CODE_NON_RIGID；三列模长 (max - min) > 1e-3 * max 或任两列
 * 夹角余弦绝对值 > 1e-2（非均匀缩放 / 剪切）-> CODE_NON_UNIFORM_SCALE；未知 flags -> CODE_BAD_FLAGS；
 * 宿主约定带 NO_ORTHONORMALIZE 而 |s - 1| > 1e-6 -> CODE_BAD_HOST_CONVENTION。以上均为 ERR_INVALID_ARGUMENT，失败不改状态。
 * 只取均匀缩放 s = 三列模长均值：此后 load_skeleton、set_skin、fit_mesh_colliders、set_collider_prims 与 set_x4_prims 的绑骨项
 * （骨架 / 骨局部空间输入）按 unit_scale * s 换算为权威米，且不减 reference_origin；旋转与平移不并入骨骼静止矩阵。
 * 世界空间输入（set_physics_rig、add_world_collider_prims、set_x4_prims 的世界绑定项、X10 抓取目标、convert_matrices /
 * convert_points）仍只乘 unit_scale、减 reference_origin，不受本函数影响。
 * 未置 NO_WORLD_UP 且未显式调用 miyura_rig_set_world_up 时，体型向上轴取 R_A^T * 宿主世界向上轴（R_A 为 arm_world 的正交化旋转；
 * 宿主世界向上轴 = 权威 +Y 对应的宿主轴）；显式 set_world_up 优先。须已设置宿主约定；成功使骨架及之后全部阶段作废
 * （须在 miyura_rig_load_skeleton 之前调用）；重新设置宿主约定会清除本设置。
 * 帧级（INPUT_SPACE_ARMATURE）每帧 arm_world 的缩放须与 s 相对差 <= 1e-3，否则该帧报 CODE_SCALE_MISMATCH；
 * out_local_pos 在 INPUT_SPACE_ARMATURE 下按 unit_scale * s 换回宿主骨架局部单位。INPUT_SPACE_WORLD 的会话要求 s = 1
 * （|s - 1| > 1e-6 时 session_create 报 CODE_BAD_SESSION_CONFIG）。热更新时 s 变化 -> CODE_TOPOLOGY_MISMATCH。 */
#define MIYURA_RIG_ARMATURE_WORLD_NO_WORLD_UP  1u  /* 仅校验并提取缩放，不从矩阵派生体型向上轴 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_armature_world(MiyuraRigContext* ctx, const void* arm_world, uint32_t flags,
                                                              MiyuraRigError* err);
/* 把 count 个宿主 4x4 矩阵（[count x 16]，元素类型与顺序按约定）转为核心矩阵（行主序 float）。
 * 世界空间工具：不受 miyura_rig_set_armature_world 影响（只乘 unit_scale）。
 * 失败时不写 out，err 的 bone_index 为出错矩阵的下标。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_convert_matrices(const MiyuraRigContext* ctx, const void* host_matrices,
                                                            uint32_t count, float* out_core_matrices, MiyuraRigError* err);
/* 把宿主位置（[count x 3]，元素类型按约定）转为核心位置：减参考原点、轴映射、单位换算，单次舍入。
 * 世界空间工具：不受 miyura_rig_set_armature_world 影响。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_convert_points(const MiyuraRigContext* ctx, const void* host_points,
                                                          uint32_t count, float* out_core_points, MiyuraRigError* err);

/* ---- 骨架与候选 ---- */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_skeleton(MiyuraRigContext* ctx, const MiyuraRigSkeletonDesc* skel,
                                                         MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_query_skeleton_diag(const MiyuraRigContext* ctx, MiyuraRigSkeletonDiag* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_bone_name(const MiyuraRigContext* ctx, uint32_t bone, char* buf,
                                                         size_t buf_cap, size_t* needed);
/* 以当前规则表的“非物理骨”模式为每根骨骼生成带理由的建议。不改变候选集合。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_suggest_candidates(MiyuraRigContext* ctx);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_suggestion(const MiyuraRigContext* ctx, uint32_t bone,
                                                          MiyuraRigSuggestion* out);
/* 设定物理候选（宿主已知的物理骨，或用户确认过的建议）。重复骨骼下标报错。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_candidates(MiyuraRigContext* ctx, const MiyuraRigCandidate* cands,
                                                          uint32_t count, MiyuraRigError* err);

/* ---- 链发现、分组 ---- */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_discover_chains(MiyuraRigContext* ctx, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_group_chains(MiyuraRigContext* ctx);  /* 使用已载入的规则与预设（可为空表） */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_info(const MiyuraRigContext* ctx, uint32_t chain,
                                                          MiyuraRigChainInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_bones(const MiyuraRigContext* ctx, uint32_t chain, uint32_t* out,
                                                           size_t cap, size_t* needed);
/* 手工指定预设：preset_index >= 0 强制使用；-1 排除该链；-2 恢复按规则自动。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_preset(MiyuraRigContext* ctx, uint32_t chain, int32_t preset_index);
/* 覆盖链的碰撞组 / 不碰撞掩码（默认取根骨的候选条目）。group = UNSPECIFIED 表示该链不做掩码过滤。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_filter(MiyuraRigContext* ctx, uint32_t chain, uint32_t group,
                                                            uint32_t ignore_mask);
/* 1.4：按链开关全部碰撞（enabled = 0 关闭主碰撞体 / X4 / X9 与预检，并置 CHAIN_FLAG_COLLISION_DISABLED；1 恢复开启）。
 * 按链根骨持久化在覆盖表里，跨发现 / 分组 / 载入预设自动保留；载入骨架或改宿主约定清空。成功使选择、预检与已构建模型作废。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_collision_enabled(MiyuraRigContext* ctx, uint32_t chain,
                                                                       uint32_t enabled);

/* ---- 碰撞体：映射、选择、预检 ---- */
/* 原语坐标与半径是骨静止矩阵局部（骨架空间长度），按 unit_scale * armature_scale 换算（见 miyura_rig_set_armature_world）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_collider_prims(MiyuraRigContext* ctx, const MiyuraRigColliderPrim* prims,
                                                              uint32_t count, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_select_colliders(MiyuraRigContext* ctx, const MiyuraRigSelectOptions* opts,
                                                            MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_selection_info(const MiyuraRigContext* ctx, uint32_t chain,
                                                              MiyuraRigSelectionInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_selection_entries(const MiyuraRigContext* ctx, uint32_t chain,
                                                                 MiyuraRigSelectionEntry* out, size_t cap, size_t* needed);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_run_preflight(MiyuraRigContext* ctx, uint32_t flags, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preflight_entries(const MiyuraRigContext* ctx, MiyuraRigPreflightEntry* out,
                                                                 size_t cap, size_t* needed);

/* ---- 模型构建与映射表 ---- */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_build_model(MiyuraRigContext* ctx, const MiyuraRigBuildOptions* opts,
                                                       MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_query_model_counts(const MiyuraRigContext* ctx, MiyuraRigModelCounts* out);
/* 构建出的核心模型（指针在下次载入 / 构建 / 销毁上下文前有效）。chains 为纯 152 字节 MiyuraChainDesc 连续数组，
 * 可直接按 chains[i] 下标访问。若需含链标志与 min_node 等扩展字段的描述，改用 miyura_rig_get_model_ex。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_model(const MiyuraRigContext* ctx, const struct MiyuraModelDesc** out);
/* 构建出的扩展链描述数组（指针在下次载入 / 构建 / 销毁上下文前有效）：强类型 const MiyuraChainDescEx*，
 * 步长 = sizeof(MiyuraChainDescEx)（核心 ABI 1.2 起为 200 字节；首版为 176 字节），
 * out_chain_count 可为 NULL。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_model_ex(const MiyuraRigContext* ctx,
                                                       const struct MiyuraChainDescEx** out_chains,
                                                       uint32_t* out_chain_count);
/* 发现序 -> 模型链下标（被跳过为 -1），长度 = 发现的链数 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_model_chain_map(const MiyuraRigContext* ctx, int32_t* out, size_t cap,
                                                               size_t* needed);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_layout(const MiyuraRigContext* ctx, MiyuraRigChainLayout* out,
                                                            size_t cap, size_t* needed);
/* 外部父变换紧凑数组每项对应的骨架骨骼下标，即输入矩阵数组中的下标；-1 表示骨架原点（单位矩阵） */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_external_parents(const MiyuraRigContext* ctx, int32_t* out, size_t cap,
                                                                size_t* needed);
/* 碰撞骨表：碰撞骨 id（模型里的 bone_id，0 起连续）-> 骨架骨骼下标（升序，去重） */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_collision_bones(const MiyuraRigContext* ctx, uint32_t* out, size_t cap,
                                                               size_t* needed);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_output_slots(const MiyuraRigContext* ctx, MiyuraRigOutputSlot* out,
                                                            size_t cap, size_t* needed);
/* 静止姿态表：每条链节点 1..N-1 在其父空间里的位置（float x3），链序拼接；供首帧“带列表重置”使用 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_rest_poses(const MiyuraRigContext* ctx, float* out, size_t cap_floats,
                                                          size_t* needed_floats);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_hinge_violations(const MiyuraRigContext* ctx, MiyuraRigHingeViolation* out,
                                                                size_t cap, size_t* needed);

/* C3 稳定域筛查结果（构建后有效；写入方式同 miyura_rig_get_hinge_violations）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_c3_screen(const MiyuraRigContext* ctx, MiyuraRigC3ScreenEntry* out, size_t cap,
                                                         size_t* needed);

/* ---- 手动接口：手动结果优先于自动规则，按根骨记录，重新发现链后仍然生效 ---- */
/* 把某根骨骼连同其整棵子树加入物理候选，并（经 discover_chains 之后）作为一条链的根。使链发现及之后的阶段作废。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_manual_add_chain_root(MiyuraRigContext* ctx, uint32_t bone);
/* 移除根骨为 bone 的那条链（连同其整棵子树，含分支子链）：这些骨骼不再是候选。若该根是手动加入的，则撤销加入。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_manual_remove_chain_root(MiyuraRigContext* ctx, uint32_t bone);
/* 清除全部手动加入 / 移除记录（不清除改绑与碰撞滤波覆盖） */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_manual_clear(MiyuraRigContext* ctx);
/* 把某条链改绑到分组（= 规则表里的第 rule_index 条规则所引用的预设）；-1 恢复自动。按根骨记录。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_group(MiyuraRigContext* ctx, uint32_t chain, int32_t rule_index);

/* ---- 预置宿主约定 ---- */
#define MIYURA_RIG_HOST_PRESET_BLENDER  0u  /* 右手、Z 向上、米、列主序、float、wxyz、相对静止姿态、骨段沿 +Y */
#define MIYURA_RIG_HOST_PRESET_UE5      1u  /* 左手、Z 向上、厘米、double、xyzw、相对父骨、骨段沿 +X；FMatrix 行向量约定的行主序 = 本库的列主序 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_host_preset(uint32_t preset_id, MiyuraRigHostConvention* out);

/* ---- 参数元数据表：每个原生参数一条，宿主据此生成界面 ---- */
#define MIYURA_RIG_PARAM_SCOPE_CHAIN       0u  /* 链级参数 */
#define MIYURA_RIG_PARAM_SCOPE_NODE_CURVE  1u  /* 逐节点曲线（curve_id 有效） */
#define MIYURA_RIG_PARAM_SCOPE_WIND        2u  /* 预设里的湍流参数（本库层，不进核心） */
#define MIYURA_RIG_PARAM_SCOPE_EXTENSION   3u  /* 扩展参数（已接入扩展的字段；MiyuraRigParamInfo.reserved0 = 扩展编号） */
#define MIYURA_RIG_PARAM_TYPE_FLOAT   0u
#define MIYURA_RIG_PARAM_TYPE_ENUM    1u  /* 整数枚举，min / max 为取值范围 */
#define MIYURA_RIG_PARAM_TYPE_UINT64  2u  /* 种子 */
#define MIYURA_RIG_PARAM_TIER_BASIC     0u
#define MIYURA_RIG_PARAM_TIER_ADVANCED  1u
#define MIYURA_RIG_PARAM_FLAG_HAS_MIN             1u
#define MIYURA_RIG_PARAM_FLAG_HAS_MAX             2u
#define MIYURA_RIG_PARAM_FLAG_PENDING_EXTENSION   4u  /* 保留：曾用于等待扩展规格定稿的行；X1 接入后不再有行带此标志 */
#define MIYURA_RIG_PARAM_FLAG_SENTINEL_MINUS_ONE  8u  /* 允许特殊值 -1（move_cancel：停用静态值） */
#define MIYURA_RIG_PARAM_CURVE_NONE  0xFFFFFFFFu
#define MIYURA_RIG_PARAM_TEXT_NAME      1u  /* 参数名（与预设 JSON 字段一致，ASCII） */
#define MIYURA_RIG_PARAM_TEXT_UNIT      2u  /* 单位 / 含义说明 */
#define MIYURA_RIG_PARAM_TEXT_UI_GROUP  3u  /* 界面分组名 */
typedef struct MiyuraRigParamInfo {
    uint32_t struct_size;      /* 偏移 0 */
    uint32_t scope;
    uint32_t type;
    uint32_t tier;             /* MIYURA_RIG_PARAM_TIER_* */
    uint32_t ui_group;         /* 界面分组序号（同序号同一折叠面板） */
    uint32_t ui_order;         /* 组内排序 */
    uint32_t curve_id;         /* NODE_CURVE：MIYURA_RIG_CURVE_*；否则 PARAM_CURVE_NONE */
    uint32_t flags;
    float    min_value;
    float    max_value;
    float    default_value;    /* 中性默认值：套用后不产生额外效果（不是推荐取值） */
    uint32_t reserved0;
} MiyuraRigParamInfo;
MIYURA_RIG_API uint32_t miyura_rig_param_count(void);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_param_info(uint32_t index, MiyuraRigParamInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_param_text(uint32_t index, uint32_t field, char* buf, size_t buf_cap,
                                                          size_t* needed);

/* ====================================================================== 帧级会话层 */
/* 说明：
 *   - 建模期上下文 ctx 构建完成后调用 miyura_rig_session_create 创建会话；创建后会话不再依赖 ctx 生命周期，
 *     可独立销毁 ctx。创建时一次性创建核心 MiyuraInstance 并预分配全部工作缓冲、状态快照池与紧凑历史环形缓冲。
 *   - 不同 MiyuraRigSession 可在不同线程并发调用；同一会话由宿主串行调用。
 *   - 帧循环（step_online / bake_offline）与 update_params 在 miyura_rig 内严格零堆分配。
 *     注：核心 v1 的 miyura_advance_time（策略 2/3）内部存在单次栈替待改堆分配，
 *     策略 1（MANUAL_ONLY -> miyura_step）全链路（含核心）严格零堆分配。
 *   - global_wind[3] 视为宿主轴系下的风向量（按 axis_map 做轴重排与取反，不乘 unit_scale）。
 *   - 时间倍率：dt_eff_seconds = dt_seconds * time_scale；time_scale == 0.0f 表示冻结（向核心传 0.0f，不用 pause）。
 *     策略 1（MANUAL_ONLY）按 dt_ref = dt_eff_seconds * ref_frame_rate_hz 驱动核心 miyura_step；
 *     策略 2（FIXED_SUBSTEP_INTERP）与策略 3（VARIABLE_DIRECT）传 dt_eff_seconds 给核心 miyura_advance_time。
 *   - 快照缓存模式（SNAPSHOT_CACHE）：按 snapshot_interval（K 帧）存状态快照并将紧凑输入存入历史环形缓冲。
 *     跳帧时（未置 FORCE_RESET）：目标帧 f 须在 [cache_min, cache_max + 1] 范围内，否则返回
 *     MIYURA_RIG_ERR_CACHE_MISS（CODE_CACHE_MISS）并原子保持调用前状态与输出；
 *     显式置 FORCE_RESET 时允许在目标帧重置并重新锚定缓存。 */

#define MIYURA_RIG_RUN_MODE_REFERENCE  0u
#define MIYURA_RIG_RUN_MODE_FAST       1u

#define MIYURA_RIG_TIME_POLICY_MANUAL_ONLY           1u  /* 直接驱动 miyura_step（dt_ref = dt_eff_seconds * ref_frame_rate_hz） */
#define MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP  2u  /* 核心时间适配层 miyura_advance_time：固定子步插值 */
#define MIYURA_RIG_TIME_POLICY_VARIABLE_DIRECT       3u  /* 核心时间适配层 miyura_advance_time：直接可变步长 */
/* 1.1：与策略 2 相同的参数要求与状态推进，显示输出恒延迟一个固定子步；面向实时宿主。
 * 离线批量烘焙（miyura_rig_session_bake_offline / _grab）拒收本策略的会话：返回 MIYURA_RIG_ERR_INVALID_ARGUMENT，
 * code = CODE_BAD_SESSION_CONFIG；离线烘焙宜按规格用策略 1 + GRID_STEP 在固定栅格上推进。 */
#define MIYURA_RIG_TIME_POLICY_FIXED_SUBSTEP_INTERP_CONST_DELAY 4u

/* MiyuraRigSessionConfig.flags（1.1）：其余位须为 0 */
#define MIYURA_RIG_SESSION_FLAG_DIAG_RESIDUALS 1u  /* 核心 diag_flags 位 0：提交后残差诊断；热参数，不入摘要 / 快照，
                                                     不改输出；创建与 update_params 均带上。结果经 miyura_rig_session_read_core_frame_stats 读出 */

#define MIYURA_RIG_DISCONTINUITY_RESET           0u
#define MIYURA_RIG_DISCONTINUITY_SNAPSHOT_CACHE  1u

#define MIYURA_RIG_INPUT_SPACE_WORLD     0u  /* in_matrices 已在宿主世界空间；arm_world 忽略（可为 NULL） */
#define MIYURA_RIG_INPUT_SPACE_ARMATURE  1u  /* in_matrices 在宿主骨架空间；须提供 4x4 arm_world */

#define MIYURA_RIG_FRAME_FLAG_FORCE_RESET            1u  /* 强制重置到静止姿态并清时间累加器 */
#define MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE 2u  /* 按每链预设湍流参数采样风 */
#define MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE         4u  /* 启用 frame_info.time_scale 覆盖 default_time_scale（含 0 冻结） */
/* 以下两位服务宿主固定物理时间栅格。frame_index 为参考栅格序号：一格 = 1 / ref_frame_rate_hz 秒。 */
#define MIYURA_RIG_FRAME_FLAG_GRID_STEP              8u  /* 仅策略 1：本次调用恰为一个参考步，核心 h = 有效 time_scale（默认 1），dt_seconds 只校验不参与；FORCE_RESET 时 h = 0 */
#define MIYURA_RIG_FRAME_FLAG_WIND_PER_SECOND       16u  /* 湍流 frequency 单位改为“格/秒”：位置 = frame_index * frequency * 60 / ref_frame_rate_hz；不置位为旧“格/帧”（兼容） */

typedef struct MiyuraRigSessionConfig {
    uint32_t struct_size;                   /* 偏移 0 */
    uint32_t run_mode;                      /* MIYURA_RIG_RUN_MODE_* */
    uint32_t time_policy;                   /* MIYURA_RIG_TIME_POLICY_* (1 / 2 / 3 / 4) */
    uint32_t max_substeps;                  /* 策略 2 / 4：1..64；策略 3：1；策略 1：忽略 */
    float    ref_frame_rate_hz;             /* > 0，有限（如 60.0f） */
    float    fixed_step_ref_frames;         /* 策略 2 / 4：> 0；策略 3：须为 0；策略 1：忽略 */
    float    max_variable_step_ref_frames;  /* 策略 3：> 0；策略 2 / 4：须为 0；策略 1：忽略 */
    float    teleport_distance_threshold;   /* 策略 2/3：>= 0，有限（米） */
    float    teleport_angle_threshold_rad;  /* 策略 2/3：[0, pi]，有限（弧度） */
    uint32_t discontinuity_policy;          /* MIYURA_RIG_DISCONTINUITY_* */
    uint32_t snapshot_interval;             /* SNAPSHOT_CACHE 时 >= 1（每 K 帧存一份快照） */
    uint32_t max_snapshots;                 /* SNAPSHOT_CACHE 时 >= 1（预分配快照槽位数） */
    uint32_t history_capacity;              /* SNAPSHOT_CACHE 时 >= 1（紧凑输入环形缓冲容量） */
    float    default_time_scale;            /* >= 0，有限；0 = 默认冻结；miyura_rig_session_config_default 设为 1.0f */
    uint32_t input_space;                   /* MIYURA_RIG_INPUT_SPACE_* */
    uint32_t flags;                         /* MIYURA_RIG_SESSION_FLAG_*（1.1 起）；1.0 为保留须为 0 */
} MiyuraRigSessionConfig;

typedef struct MiyuraRigSessionInfo {
    uint32_t struct_size;                   /* 偏移 0 */
    uint32_t chain_count;
    uint32_t total_node_count;
    uint32_t total_terminal_count;
    uint32_t skeleton_bone_count;
    uint32_t output_bone_count;
    uint32_t external_parent_count;
    uint32_t collision_bone_count;
    uint32_t state_bytes;
    uint32_t snapshot_interval;
    uint32_t snapshot_capacity;
    uint32_t active_snapshots;
    uint32_t history_capacity;
    uint32_t active_history_frames;
    uint32_t run_mode;
    uint32_t time_policy;
    uint32_t max_substeps;
    float    ref_frame_rate_hz;
    float    fixed_step_ref_frames;
    float    max_variable_step_ref_frames;
    float    teleport_distance_threshold;
    float    teleport_angle_threshold_rad;
    uint32_t discontinuity_policy;
    float    default_time_scale;
    uint32_t input_space;
    uint32_t has_stepped;                   /* 0/1：是否已成功步进过至少一帧 */
    int64_t  last_frame_index;              /* 最近成功帧号（未步进时为 0） */
    int64_t  cache_min_frame;               /* 缓存可回放最早帧号（无缓存时为 0） */
    int64_t  cache_max_frame;               /* 缓存可回放最新帧号（无缓存时为 0） */
} MiyuraRigSessionInfo;

typedef struct MiyuraRigFrameInfo {
    uint32_t struct_size;                   /* 偏移 0 */
    uint32_t flags;                         /* MIYURA_RIG_FRAME_FLAG_* */
    int64_t  frame_index;                   /* 帧号 */
    float    dt_seconds;                    /* >= 0，有限 */
    float    time_scale;                    /* USE_TIME_SCALE 置位时有效（>= 0，有限；0 冻结） */
    float    global_wind[3];                /* 宿主轴系下的风向量（有限） */
    float    blend_weight;                  /* [0, 1]：0 纯动画，1 纯物理 */
    /* 1.5 尾部：struct_size >= 48 时读取；== 40 为 1.4 及以前的布局，两字段按 0；(40, 48) 报 CODE_BAD_FRAME_INFO */
    float    move_cancel_override;          /* 40：[0, 1]，有限；核心 move_cancel_override（1.0 对所有链强制全额抵消，
                                               其余值只对 move_cancel == -1 的链起作用）；
                                               逐链覆盖见 miyura_rig_session_set_chain_move_cancel_override */
    uint32_t core_frame_flags;              /* 44：MIYURA_RIG_CORE_FRAME_*；其余位须为 0 */
} MiyuraRigFrameInfo;

/* MiyuraRigFrameInfo.core_frame_flags（1.5，C10）：原样交核心 pause / skip（不以 time_scale = 0 代替）。
 *   PAUSE：核心本步冻结；SKIP：核心不推进、不改状态，按当前状态写输出（策略 1 不消耗核心帧号）。
 * bake_offline / _grab 的 frame_infos 数组步长取 frame_infos[0].struct_size（40 或 >= 48），各元素 struct_size 须相同。 */
#define MIYURA_RIG_CORE_FRAME_PAUSE 1u
#define MIYURA_RIG_CORE_FRAME_SKIP  2u
#define MIYURA_RIG_FRAME_INFO_SIZE_V10 40u

typedef struct MiyuraRigFrameStats {
    uint32_t struct_size;                   /* 偏移 0 */
    float    max_fk_head_error;             /* 只写旋转时 FK 重建骨骼头位置与核心节点位置的最大偏差（米） */
    int32_t  max_fk_error_chain;            /* 出现最大偏差的模型链下标；无则为 -1 */
    uint32_t executed_substeps;             /* 实际执行的子步数（offline 为全部帧之和） */
    uint32_t reset_triggered;               /* 触发重置的次数（online 为 0/1） */
    uint32_t replayed_frames;               /* 快照缓存重演的帧数 */
    uint32_t active_snapshots;              /* 调用结束时有效快照数 */
    uint32_t active_history_frames;         /* 调用结束时有效历史帧数 */
} MiyuraRigFrameStats;

/* 用推荐默认值初始化 MiyuraRigSessionConfig：REFERENCE、FIXED_SUBSTEP_INTERP (60Hz, fixed=1, max_substeps=4)、
 * DISCONTINUITY_RESET、default_time_scale = 1.0f、INPUT_SPACE_WORLD。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_config_default(MiyuraRigSessionConfig* out);

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_create(const MiyuraRigContext* ctx,
                                                         const MiyuraRigSessionConfig* cfg,
                                                         MiyuraRigSession** out_sess,
                                                         MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_destroy(MiyuraRigSession* sess);  /* NULL 返回 OK */

MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_query_info(const MiyuraRigSession* sess,
                                                             MiyuraRigSessionInfo* out);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_output_bones(const MiyuraRigSession* sess, uint32_t* out,
                                                                   size_t cap, size_t* needed);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_output_slots(const MiyuraRigSession* sess, MiyuraRigOutputSlot* out,
                                                                   size_t cap, size_t* needed);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_chain_layout(const MiyuraRigSession* sess,
                                                                   MiyuraRigChainLayout* out, size_t cap,
                                                                   size_t* needed);

/* 在线单帧步进：in_matrices 为 [skeleton_bone_count x 16]（按宿主约定格式），
 * arm_world 为 [16]（INPUT_SPACE_ARMATURE 必填，INPUT_SPACE_WORLD 可为 NULL）。
 * out_local_quats 为 [output_bone_count x 4]（按 quat_order），out_local_pos 可为 NULL（非空时为 [output_bone_count x 3]）。
 * out_stats 与 err 均可为 NULL。失败时不写任何输出并保持会话状态不变。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_step_online(MiyuraRigSession* sess,
                                                            const void* in_matrices,
                                                            const void* arm_world,
                                                            const MiyuraRigFrameInfo* frame_info,
                                                            float* out_local_quats,
                                                            float* out_local_pos,
                                                            MiyuraRigFrameStats* out_stats,
                                                            MiyuraRigError* err);

/* 离线批量烘焙：in_matrices_all 为 [n_frames x skeleton_bone_count x 16]，
 * arm_world_all 为 [n_frames x 16]（INPUT_SPACE_WORLD 可为 NULL），
 * frame_infos 为 [n_frames]，out_local_quats_all 为 [n_frames x output_bone_count x 4]，
 * out_local_pos_all 可为 NULL（非空时为 [n_frames x output_bone_count x 3]）。
 * 第 k 帧失败时，出错帧及之后帧的输出不写，会话保持在第 k-1 帧状态，err->frame_index 为出错帧号。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_bake_offline(MiyuraRigSession* sess,
                                                             const void* in_matrices_all,
                                                             const void* arm_world_all,
                                                             const MiyuraRigFrameInfo* frame_infos,
                                                             uint32_t n_frames,
                                                             float* out_local_quats_all,
                                                             float* out_local_pos_all,
                                                             MiyuraRigFrameStats* out_stats,
                                                             MiyuraRigError* err);

/* 1.1：读出核心帧统计，原样转调核心 miyura_read_frame_stats。
 *   - out_core_stats 的布局即核心 MiyuraFrameStats，out_size 须等于核心头文件中的 sizeof(MiyuraFrameStats)（ABI 1.2 为 208），
 *     否则返回 MIYURA_RIG_ERR_INVALID_STRUCT_SIZE。本头文件不包含核心头文件，以免宿主的头文件副本依赖核心头文件。
 *   - core_chain_index：核心模型链序（与 miyura_rig_session_get_chain_layout 的数组下标一致，发现序见 src_chain）；-1 为汇总。
 *     越界返回 MIYURA_RIG_ERR_INVALID_ARGUMENT，code = CODE_BAD_INDEX。
 *   - 内容只反映最近一次核心调用：在线一帧对应一次；bake_offline 多帧时只剩最后一帧，rig 不做跨帧聚合；
 *     快照缓存命中而未调用核心时不刷新。丢时间区（偏移 192..207）不受 DIAG_RESIDUALS 控制。
 *   - 失败时不写 out_core_stats；核心返回错误时为 MIYURA_RIG_ERR_CORE_REJECTED（code = CODE_CORE_RUNTIME_ERROR，core_status 为核心状态码）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_read_core_frame_stats(const MiyuraRigSession* sess,
                                                                      int32_t core_chain_index,
                                                                      void* out_core_stats, uint32_t out_size,
                                                                      MiyuraRigError* err);

/* 会话级水平地面（1.5），交给核心地面。会话级输入，不写入 .miyura 资产。
 *   - 开启后对每条核心链写 ground_rect（无界：y_in == y_out = 地面高度 + margin - 根半径(c)），
 *     使节点阈值为“地面高度 + margin + 节点半径”；
 *   - point、normal 为宿主世界空间（同 X4 世界绑定原语的换算：减原点、轴映射、乘 unit_scale）；normal 换算后须为权威空间 +Y
 *     （核心地面只能是水平面），否则 MIYURA_RIG_ERR_INVALID_ARGUMENT + CODE_BAD_COLLIDER；斜坡 / 骨附着平面请用 X4 kind 4；
 *   - margin 为宿主单位、>= 0（宿主默认 0.012 m）；point / normal / margin 非有限为 CODE_NON_FINITE_INPUT，负 margin 为 CODE_BAD_COLLIDER；
 *   - g 为 NULL 或 flags == 0 时关闭（恢复默认，输出与从未调用逐位相同）；未知标志位为 CODE_BAD_FLAGS；失败不改状态；
 *   - 库默认关闭。自下一次步进起生效；根半径随 update_params 刷新后自动重写。地面不入快照缓存历史：使用快照缓存时，
 *     宜在首次步进前设置并保持不变；
 *   - 与构建位 MIYURA_RIG_BUILD_HINGE_YIELD（1024）配合时，地面穿入判据使用这里的地面（宿主开地面时宜同时置该位）。
 * get_ground：读回最近一次成功设置的值（关闭时 flags = 0，其余字段为 0）。out_g->struct_size 须 >= sizeof(MiyuraRigGround)。 */
#define MIYURA_RIG_GROUND_FLAG_ENABLED 1u
typedef struct MiyuraRigGround {
    uint32_t struct_size;   /* 偏移 0 */
    uint32_t flags;         /* MIYURA_RIG_GROUND_FLAG_* */
    double   point[3];      /* 偏移 8：地面上一点（宿主世界空间） */
    double   normal[3];     /* 偏移 32：地面法向（宿主世界空间，须映射为权威 +Y） */
    double   margin;        /* 偏移 56：裕量（宿主单位，>= 0）；sizeof = 64 */
} MiyuraRigGround;
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_set_ground(MiyuraRigSession* sess, const MiyuraRigGround* g,
                                                            MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_ground(const MiyuraRigSession* sess, MiyuraRigGround* out_g,
                                                            MiyuraRigError* err);

/* ---- 会话级帧输入（1.5）----
 * 均为会话级输入，不写入 .miyura 资产，不触发 build_model；库默认全关（与从未调用逐位相同）；失败不改状态。
 * 与地面相同，不入快照缓存历史：使用快照缓存时宜在首次步进前设置并保持不变。chain 参数一律为核心模型链序
 * （miyura_rig_session_get_chain_layout 的下标），-1 表示全部链；越界为 CODE_BAD_INDEX。
 *
 * C4 动态碰撞体（核心）：每次调用整体替换。colliders 为宿主世界空间（同地面的换算：减原点、轴映射、
 *   乘 unit_scale；半径乘 unit_scale，平面法向只做轴映射并单位化，AABB 换算后逐分量重排最小 / 最大角点）。
 *   chain_ranges 为 NULL 时每条链都测全部 count 个；否则为 [chain_count x 2] 的 {offset, count} 逐链切片（须在 [0, count] 内，
 *   否则 CODE_BAD_INDEX）。count = 0 或 colliders 为 NULL 时清除。flags 见 MIYURA_RIG_SESSION_INPUT_*。
 *   上限同核心 4096 条（CODE_LIMIT_EXCEEDED）。单条不合法（未知 type、负 / 非有限半径或摩擦、球的 point_b 非零、
 *   零长法向、reserved 非 0、坐标非有限）为 CODE_BAD_COLLIDER，obj_index 为条目下标。
 *   skip_static_collision = 1 的链动态体照常生效（核心语义）。 */
#define MIYURA_RIG_SESSION_INPUT_ONE_SHOT 1u  /* 只用于下一次成功的步进（step_online 一次或 bake_offline 的第一帧），之后自动清除 */
typedef struct MiyuraRigDynamicCollider {
    uint32_t type;        /* 1 球 / 2 胶囊 / 3 平面 / 4 椭球 / 5 AABB（核心） */
    float    radius;      /* 宿主单位，>= 0 */
    float    friction;    /* >= 0，有限（核心：命中时取较小者） */
    uint32_t reserved;    /* 须为 0 */
    double   point_a[3];  /* 偏移 16：球心 / 胶囊与椭球端点 A / 平面上一点 / AABB 一角 */
    double   point_b[3];  /* 偏移 40：胶囊与椭球端点 B / 平面法向 / AABB 对角；球须全 0；sizeof = 64 */
} MiyuraRigDynamicCollider;
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_set_dynamic_colliders(MiyuraRigSession* sess,
                                                                       const MiyuraRigDynamicCollider* colliders,
                                                                       uint32_t count, const uint32_t* chain_ranges,
                                                                       uint32_t flags, MiyuraRigError* err);

/* C5 逐节点外力（核心 node_external_forces）：forces 为 [total_node_count x 3]（核心扁平节点序，
 *   即 get_chain_layout 的 first_flat_node 起 node_count 个；各链根节点那一项不用但须有限），宿主轴系、宿主长度单位
 *   （轴映射并乘 unit_scale）。NULL 清除；全零的链交核心 NULL（零开销）。flags 见 MIYURA_RIG_SESSION_INPUT_*。
 *   非有限为 CODE_NON_FINITE_INPUT。预热（miyura_rig_session_warmup）同样带上。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_set_node_forces(MiyuraRigSession* sess, const float* forces,
                                                                 uint32_t flags, MiyuraRigError* err);

/* C6 逐链帧标志（核心 enable_secondary_env / skip_static_collision）：持续生效直到再次设置。
 *   二级环境碰撞体来自构建期带 MIYURA_RIG_COLLIDER_LAYER_SECONDARY 的世界碰撞体（或资产的 secondary_env_colliders）；
 *   未开 ENABLE_SECONDARY_ENV 时二级层零碰撞。未知位为 CODE_BAD_FLAGS。get 读回单链当前值。 */
#define MIYURA_RIG_CHAIN_FRAME_ENABLE_SECONDARY_ENV  1u
#define MIYURA_RIG_CHAIN_FRAME_SKIP_STATIC_COLLISION 2u
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_set_chain_frame_flags(MiyuraRigSession* sess, int32_t chain,
                                                                       uint32_t flags, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_chain_frame_flags(const MiyuraRigSession* sess, uint32_t chain,
                                                                       uint32_t* out_flags, MiyuraRigError* err);

/* C7 逐链移动抵消覆盖：value 在 [0, 1] 时该链改用此值（优先于 FrameInfo.move_cancel_override）；value < 0（如 -1）清除。
 *   核心：1.0 强制该链全额抵消，其余值只对 move_cancel == -1 的链起作用；非有限或 > 1 为 CODE_OUT_OF_RANGE。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_set_chain_move_cancel_override(MiyuraRigSession* sess, int32_t chain,
                                                                                float value, MiyuraRigError* err);

/* C9 预热（核心 miyura_warmup）：按给定姿态（同 step_online 的 in_matrices / arm_world 约定）跑 rounds 轮
 *   （<= 10000，否则 CODE_LIMIT_EXCEEDED；0 为空操作），global_wind 为宿主轴系 [3]，可为 NULL（零风）。
 *   只改核心状态，不写输出、不改帧号；带上当前动态碰撞体、逐节点外力与逐链帧标志，不带移动抵消覆盖（核心）。
 *   首帧策略：会话尚未步进（核心已完成步数为 0）时做过预热，随后第一帧不再发 reset_mode = 2（不覆盖预热结果）；
 *   FORCE_RESET 或时间不连续重置仍回到初始状态（在线宿主宜改用 set_deferred_warmup）。
 *   只接受 DISCONTINUITY_RESET 的会话（快照缓存会话为 CODE_BAD_SESSION_CONFIG）。
 * 延迟预热（核心 miyura_set_deferred_warmup / get）：下一次核心步进先预热 rounds 轮（0 取消；<= 10000；
 *   同样只接受 DISCONTINUITY_RESET 的会话）。不允许延迟预热与 reset_mode = 2 同帧：待消费时首帧不发 reset_mode = 2
 *   （从核心初始静止状态起步）；FORCE_RESET / 时间不连续重置会回到初始状态并清掉待消费的轮数（宜在重置帧之后再设）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_warmup(MiyuraRigSession* sess, const void* in_matrices,
                                                        const void* arm_world, const float* global_wind,
                                                        uint32_t rounds, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_set_deferred_warmup(MiyuraRigSession* sess, uint32_t rounds,
                                                                     MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_deferred_warmup(const MiyuraRigSession* sess,
                                                                     uint32_t* out_rounds, MiyuraRigError* err);

/* ---- 跨链目标链（1.5；核心 target_chain_index）与同伴引用（1.5；核心 companions）----
 * 两者都是建模期设置，按链根骨记在上下文覆盖里（重新发现链后仍跟随同一根骨），构建时换算为核心模型链号写入；库默认全不设置
 * （与从未调用逐位相同）。chain 一律为发现序链号（miyura_rig_get_chain_info 的下标），须已发现链；成功使已构建模型作废。
 *
 * set_chain_target：target_chain = -1 清除；否则须为另一条链（自指 -> CODE_BAD_CHAIN_REF）。显式设置不做静距门禁。
 *   构建时目标链须参与构建（否则 CODE_BAD_CHAIN_REF）；有任一目标时，模型链序按“父链、目标链先于本链”稳定拓扑重排
 *   （无目标时链序不变），父链 / 目标关系成环 -> CODE_BAD_CHAIN_REF。目标链推斥使所在实例走分阶段群组管线；
 *   与 X9 并存时核心对该链对自动跳过 X9。
 * auto_target_chains：对预设 preset_name 的参与构建链，按同高度带环分组（不排除头 / 臂区，可用于发束）、环中心方位角排序，
 *   在相邻方位角间隙最大处断开，其后各链依次以前一条链为目标（开环，链对单向推斥）；先清除该预设全部链的目标。
 *   默认带静姿零穿插门禁：构建时本链任一非根节点与目标链任一非根节点静距 < 两节点碰撞半径之和则不写该目标（避免首帧爆弹）。
 *   不满 2 条链的环不设目标。默认关闭：闭环裙宜用 X2 + X9，不要整圈开 G10。
 * get_chain_target：设置值与（已构建时）实际写入核心的目标。 */
#define MIYURA_RIG_TARGET_AUTO_NO_GATE             1u  /* 不做静距门禁 */
#define MIYURA_RIG_TARGET_AUTO_TERMINAL_LAST_BONE  2u  /* 环分组按 TERMINAL_LAST_BONE 构建位的节点几何（与 X2 建议同义） */
typedef struct MiyuraRigTargetAutoOptions {
    uint32_t struct_size;   /* >= 16 */
    uint32_t flags;         /* MIYURA_RIG_TARGET_AUTO_* */
    uint32_t reserved0;     /* 须为 0 */
    uint32_t reserved1;     /* 须为 0 */
} MiyuraRigTargetAutoOptions;
typedef struct MiyuraRigChainTargetInfo {
    uint32_t struct_size;    /* >= 24 */
    int32_t  target_chain;   /* 设置值（发现序；-1 无） */
    uint32_t gate;           /* 1 = 构建时做静距门禁（自动设置） */
    int32_t  built_target;   /* 已构建：写入核心的目标（发现序）；未构建、未设置或被门禁跳过为 -1 */
    uint32_t gated;          /* 已构建且被静距门禁跳过 = 1 */
    uint32_t reserved0;
} MiyuraRigChainTargetInfo;
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_target(MiyuraRigContext* ctx, uint32_t chain, int32_t target_chain,
                                                          MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_auto_target_chains(MiyuraRigContext* ctx, const char* preset_name,
                                                            size_t preset_name_len, const MiyuraRigTargetAutoOptions* opts,
                                                            MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_target(const MiyuraRigContext* ctx, uint32_t chain,
                                                          MiyuraRigChainTargetInfo* out, MiyuraRigError* err);

/* set_chain_companions：替换链 chain 节点 node（1..N-1）的同伴列表（count = 0 清除）。核心语义（myr_pipeline_group / myr_segment）：
 *   用本链的静态主碰撞体缓存，对同伴链节点 (chain, node) 及其纵向骨段 (node-1, node) 做静态碰撞——是“借用本链碰撞体”，
 *   不是链间互撞，也不是横向裙缝碰撞。库从不自动生成；不要给共用同一组身体碰撞体的相邻裙链互挂（会重复求值、绕过各链
 *   radius_override / min_node）；用于碰撞体集合互补的显式共享，或单链静态碰撞体超 63 上限时的分层代理。
 *   设置时校验：node >= 1、count <= 16、引用链 != 本链、引用节点 >= 1、无重复（否则 CODE_BAD_CHAIN_REF）；
 *   构建时校验：本链与引用链都参与构建、node / 引用节点 < 各自节点数、实例合计 <= 4096（否则 CODE_BAD_CHAIN_REF）。
 *   本库链恒为 compute_mode = AUTO，单链模式限制自然满足。导出 .miyura 时随 model 写出、读入时原样恢复。
 * get_chain_companions：读回设置值（先传 out = NULL 查询 needed）。 */
typedef struct MiyuraRigCompanionRef {
    uint32_t chain;  /* 发现序链号 */
    uint32_t node;   /* 该链节点序号，>= 1 */
} MiyuraRigCompanionRef;
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_companions(MiyuraRigContext* ctx, uint32_t chain, uint32_t node,
                                                              const MiyuraRigCompanionRef* refs, uint32_t count,
                                                              MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_companions(const MiyuraRigContext* ctx, uint32_t chain, uint32_t node,
                                                              MiyuraRigCompanionRef* out, size_t cap, size_t* needed);
/* set_collider_node_mask（1.5；核心，需核心 ABI 1.3）：为链 chain（发现序）对静态主碰撞体
 *   collider（原语下标，同 miyura_rig_get_selection_entries 的 collider 字段）设节点排除掩码。位 k（0..62）= 节点 k 跳过该碰撞体，
 *   位 63 = 节点 >= 63 全部跳过；0 = 清除（库默认）。与 min_node 叠加：点碰撞 g < min_node 或 ex(g) 跳过；骨段 g -> g+1
 *   还要求 !ex(g + 1)；ROOT_EXIT 骨段只看 ex(1)。按链根骨记在上下文覆盖里；该原语未被本链选中时不生效。
 *   成功使已构建模型作废（热参数，但本库按建模期设置处理）。导出 .miyura 时写入 node_exclude_mask。
 * get_collider_node_mask：读回设置值（未设置为 0）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_collider_node_mask(MiyuraRigContext* ctx, uint32_t chain, uint32_t collider,
                                                                uint64_t exclude_mask, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_collider_node_mask(const MiyuraRigContext* ctx, uint32_t chain,
                                                                uint32_t collider, uint64_t* out_mask);

/* ---- 五点朝向参考（1.5；核心 orient_ref）----
 * 建模期设置，按（链根骨, 节点）记在上下文覆盖里；chain 与各目标的 chain 一律为发现序链号（须已发现）。
 * node 为 1..node_count-1（节点 0 为链根，不可设）；目标 node 为该链节点号（is_terminal = 1 时取该链终端矩阵，node 须为 0，
 * 构建时该链须有终端骨）。ref 为 NULL 清除。成功使已构建模型作废。构建时目标链须参与构建（否则 CODE_BAD_CHAIN_REF），
 * local_correction 由本库按静止姿态反算（静止时朝向参考的输出与关闭时一致，单精度舍入内）；静止时五点退化的节点
 * 不启用。显式设置优先于预设 auto_orient_ref 的自动值。会话在有任一朝向参考节点时按核心含缩放矩阵（mat_s）投影输出。
 * 预设可选键 "auto_orient_ref": 1（默认 0）：同一预设的链（>= 3 条）按链根绕环中心的方位角排成闭环，
 * 每个非根节点取 N = (c, i)、U = (c, i-1)、D = (c, i+1)（末节点取 (c, i)）、L / R = 环上左右邻链同号节点（越界取其末节点）。 */
typedef struct MiyuraRigOrientTarget {
    uint32_t chain;        /* 发现序链号 */
    uint32_t node;         /* 节点号；is_terminal = 1 时须为 0 */
    uint32_t is_terminal;  /* 0 / 1 */
} MiyuraRigOrientTarget;
typedef struct MiyuraRigOrientRef {
    uint32_t struct_size;  /* 偏移 0 */
    uint32_t flags;        /* 须为 0 */
    MiyuraRigOrientTarget n, u, d, l, r;  /* 偏移 8 起，各 12 字节；sizeof = 68 */
} MiyuraRigOrientRef;
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_node_orient_ref(MiyuraRigContext* ctx, uint32_t chain, uint32_t node,
                                                             const MiyuraRigOrientRef* ref, MiyuraRigError* err);
/* 读回显式设置（未设置时 *out_set = 0，out 只回填 struct_size）。out->struct_size 须 >= sizeof(MiyuraRigOrientRef)。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_node_orient_ref(const MiyuraRigContext* ctx, uint32_t chain, uint32_t node,
                                                             MiyuraRigOrientRef* out, uint32_t* out_set);
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigOrientRef) == 68, "OrientRef size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigTargetAutoOptions) == 16, "TargetAutoOptions size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigChainTargetInfo) == 24, "ChainTargetInfo size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigCompanionRef) == 8, "CompanionRef size");

/* 参数热更新。约定：宿主改参数后，ctx 必须处于“已构建”状态：
 *   - 载入新规则 / 预设（miyura_rig_load_rules / load_presets）：此前构建成功过的上下文会用同样的选项（碰撞体选择、预检、
 *     构建标志）自动重新分组 / 选择 / 预检 / 构建，因此宿主只需 load_presets 再 update_params；若重新派生失败
 *     （新预设使某链无法构建等），上下文保持“已作废”，update_params 返回 WRONG_STATE，宿主应走完整流程读取错误；
 *   - 改实例级设置 / 显式启用（miyura_rig_set_extension_*）使构建结果作废，须手动 miyura_rig_build_model。
 * ctx 的生效预设与实例级设置经核心 miyura_update_params 原子替换会话里的参数
 * （链级参数、逐节点曲线采样值、扩展参数块的热字段，拓扑字段沿用），不清空节点位置与速度，严格零堆分配。
 * 拓扑改动（链数、节点数、父子关系、碰撞体数量与绑定、启用的扩展集合与扩展拓扑字段）返回
 * MIYURA_RIG_ERR_INVALID_ARGUMENT + MIYURA_RIG_CODE_TOPOLOGY_MISMATCH，必须重建会话；核心以数值定义域拒收返回
 * MIYURA_RIG_ERR_CORE_REJECTED（MiyuraRigError.core_status 与 reserved0 = 核心 field_code）。
 * 失败时会话参数保持调用前的状态。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_update_params(MiyuraRigSession* sess,
                                                              const MiyuraRigContext* ctx,
                                                              MiyuraRigError* err);

/* ====================================================================== 扩展参数（追加）
 * 扩展编号 1..10 对应核心 X1..X10。已接入的扩展（目前 X1）：预设里写 "extensions": {"x1": {...}}，
 * 逐节点 / 逐链字段随预设走；实例级字段（X2/X9 的迭代次数等）与“显式启用”由下面的入口设置。
 * 启用规则：某扩展启用 = 至少一条链的生效预设或实例级设置使其非中性，或被显式启用。全中性且未显式启用时不启用，
 * 实例与未装扩展前逐字节一致。启用集合属于拓扑：改变它必须重建会话。
 * 设置类入口使已构建的模型作废（须重新 miyura_rig_build_model）。 */
typedef struct MiyuraRigExtensionInfo {
    uint32_t struct_size;      /* 偏移 0 */
    uint32_t extension_id;
    uint32_t version;
    uint32_t implemented;      /* 0/1：已接入；0 的扩展不能被设置或启用，预设里写它的键报 CODE_EXT_NOT_IMPLEMENTED */
    uint32_t field_count;      /* 字段数（逐节点 + 逐链 + 实例级） */
    uint32_t reserved0;
    char     key[8];           /* 预设里 extensions 下的键名，NUL 结尾："x1"… */
} MiyuraRigExtensionInfo;
MIYURA_RIG_API uint32_t miyura_rig_extension_count(void);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_extension_info(uint32_t index, MiyuraRigExtensionInfo* out);
/* 设置实例级字段。values 为 count 个 float（整数字段取整数值）；count 必须等于字段分量数。
 * 未知扩展 / 字段 -> NOT_FOUND；未接入 -> UNSUPPORTED；越界或非有限 -> INVALID_ARGUMENT。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_extension_param(MiyuraRigContext* ctx, uint32_t extension_id,
                                                              const char* name, size_t name_len, const float* values,
                                                              uint32_t count, MiyuraRigError* err);
/* 读取实例级字段（未设置得到中性值）；*count 为字段分量数，cap 不足返回 BUFFER_TOO_SMALL。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_extension_param(const MiyuraRigContext* ctx, uint32_t extension_id,
                                                              const char* name, size_t name_len, float* out,
                                                              uint32_t cap, uint32_t* count);
/* 显式启用（enabled = 1）或撤销显式启用（0）；撤销后仍按非中性判定。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_extension_enabled(MiyuraRigContext* ctx, uint32_t extension_id,
                                                                uint32_t enabled, MiyuraRigError* err);
/* 已构建模型启用的扩展编号（升序）/ 会话创建时固化的启用集合（升序）。needed 为个数。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_model_extensions(const MiyuraRigContext* ctx, uint32_t* out, size_t cap,
                                                               size_t* needed);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_get_extensions(const MiyuraRigSession* sess, uint32_t* out, size_t cap,
                                                                 size_t* needed);

/* ====================================================================== 布局断言（64 位） */
MIYURA_RIG_STATIC_ASSERT(sizeof(void*) == 8, "miyura_rig: 64-bit only");
MIYURA_RIG_STATIC_ASSERT(sizeof(float) == 4, "miyura_rig: float must be binary32-sized");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigVersionInfo, struct_size) == 0, "VersionInfo.struct_size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigVersionInfo, build_id) == 16, "VersionInfo.build_id");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigVersionInfo) == 24, "VersionInfo size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigError, struct_size) == 0, "Error.struct_size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigError, byte_offset) == 16, "Error.byte_offset");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigError, path_length) == 32, "Error.path_length");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigError, message) == 40, "Error.message");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigError, frame_index) == 48, "Error.frame_index");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigError, path) == 56, "Error.path");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigError, chain_index) == 312, "Error.chain_index");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigError, bone_name) == 328, "Error.bone_name");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigError) == 392, "Error size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigCounts) == 16, "Counts size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigRuleInfo) == 16, "RuleInfo size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigClassifyResult, preset_index) == 28, "Classify.preset_index");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigClassifyResult) == 48, "Classify size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigWindParams, seed) == 8, "Wind.seed");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigWindParams, frequency) == 16, "Wind.frequency");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigWindParams) == 32, "Wind size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigPresetInfo, has_wind) == 36, "PresetInfo.has_wind");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigPresetInfo, wind) == 40, "PresetInfo.wind");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigPresetInfo) == 72, "PresetInfo size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigHostConvention, axis_map) == 32, "HostConvention.axis_map");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigHostConvention, unit_scale) == 104, "HostConvention.unit_scale");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigHostConvention) == 136, "HostConvention size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigBoneEntry) == 24, "BoneEntry size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigSkeletonDesc, bones) == 8, "SkeletonDesc.bones");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigSkeletonDesc) == 40, "SkeletonDesc size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigSkeletonDiag) == 32, "SkeletonDiag size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigCandidate) == 16, "Candidate size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigSuggestion) == 16, "Suggestion size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigChainInfo) == 72, "ChainInfo size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigColliderPrim, radius) == 24, "ColliderPrim.radius");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigColliderPrim) == 80, "ColliderPrim size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigSelectionInfo) == 40, "SelectionInfo size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigSelectionEntry) == 16, "SelectionEntry size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigPreflightEntry) == 16, "PreflightEntry size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigModelCounts, c3_clamped_node_count) == 64, "ModelCounts.c3_clamped_node_count");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigModelCounts) == 80, "ModelCounts size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigBuildOptions, profile_version) == 12, "BuildOptions.profile_version");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigBuildOptions) == 16, "BuildOptions size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigC3ScreenEntry) == 76, "C3ScreenEntry size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigChainLayout) == 32, "ChainLayout size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigOutputSlot, node_to_bone) == 16, "OutputSlot.node_to_bone");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigOutputSlot) == 80, "OutputSlot size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigHingeViolation) == 32, "HingeViolation size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigParamInfo) == 48, "ParamInfo size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigExtensionInfo) == 32, "ExtensionInfo size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigSessionConfig, struct_size) == 0, "SessionConfig.struct_size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigSessionConfig, discontinuity_policy) == 36, "SessionConfig.discontinuity_policy");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigSessionConfig, default_time_scale) == 52, "SessionConfig.default_time_scale");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigSessionConfig) == 64, "SessionConfig size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigSessionInfo, struct_size) == 0, "SessionInfo.struct_size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigSessionInfo, state_bytes) == 32, "SessionInfo.state_bytes");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigSessionInfo, last_frame_index) == 104, "SessionInfo.last_frame_index");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigSessionInfo, cache_min_frame) == 112, "SessionInfo.cache_min_frame");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigSessionInfo, cache_max_frame) == 120, "SessionInfo.cache_max_frame");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigSessionInfo) == 128, "SessionInfo size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigFrameInfo, struct_size) == 0, "FrameInfo.struct_size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigFrameInfo, frame_index) == 8, "FrameInfo.frame_index");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigFrameInfo, global_wind) == 24, "FrameInfo.global_wind");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigFrameInfo, blend_weight) == 36, "FrameInfo.blend_weight");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigFrameInfo, move_cancel_override) == 40, "FrameInfo.move_cancel_override");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigFrameInfo, core_frame_flags) == 44, "FrameInfo.core_frame_flags");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigFrameInfo) == 48, "FrameInfo size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigDynamicCollider) == 64, "DynamicCollider size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigDynamicCollider, point_b) == 40, "DynamicCollider.point_b");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigFrameStats, struct_size) == 0, "FrameStats.struct_size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigFrameStats, max_fk_error_chain) == 8, "FrameStats.max_fk_error_chain");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigFrameStats, active_history_frames) == 28, "FrameStats.active_history_frames");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigFrameStats) == 32, "FrameStats size");

/* ======================================================================== 阶段 3：扩展的宿主输入（各段归属不同任务，只在本段内追加）
 * ---- X2 横向连携配对、X4 扩展碰撞体---- */

/* ---- X2 相邻链横向连携：宿主声明连接配对（链号按发现序；rest_distance 由本库在静止姿态逐对测量，宿主不提供） ----
 * 配对的两条链须属于分阶段群组管线（实例内任一链的预设 collision_mode != 0 时全部链属于群组），
 * 并在 build_model 时检查（带链名的错误）。iteration_count 是实例级字段：miyura_rig_set_extension_param(ctx, 2,
 * "iteration_count", ...)。热更新 stiffness / max_stretch_ratio：重新 set_x2_links（同拓扑）-> build_model -> update_params。
 * 元素类型为不带 struct_size 的纯值类型。 */
typedef struct MiyuraRigX2Link {
    uint32_t chain_a;            /* 发现序链号；chain_a > chain_b 时库自动对调 */
    uint32_t chain_b;
    uint32_t first_depth;        /* >= 1：链内非根节点下标 */
    uint32_t pair_count;         /* >= 1：连续同深度配对数 */
    float    stiffness;          /* [+0, 1]，拒收 -0 */
    float    max_stretch_ratio;  /* [1, 1000] */
} MiyuraRigX2Link;

#define MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP         1u  /* 每组 >= 3 条链时追加首尾闭环 */
#define MIYURA_RIG_X2_SUGGEST_TERMINAL_LAST_BONE 2u  /* 按 BUILD_TERMINAL_LAST_BONE 的节点数计 pair_count */
typedef struct MiyuraRigX2SuggestOptions {
    uint32_t struct_size;        /* 偏移 0 */
    uint32_t flags;
    float    stiffness;          /* 填入每条建议 */
    float    max_stretch_ratio;
} MiyuraRigX2SuggestOptions;

/* 整体替换 X2 连接声明（count = 0 清空）。需已发现链。库归一化并按 (chain_a, chain_b, first_depth) 稳定升序保存。
 * 成功使已构建模型作废。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_x2_links(MiyuraRigContext* ctx, const MiyuraRigX2Link* links, uint32_t count,
                                                        MiyuraRigError* err);
/* 读回归一化、排序后的声明（先传 out = NULL 查询 needed） */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_x2_links(const MiyuraRigContext* ctx, MiyuraRigX2Link* out, size_t cap,
                                                        size_t* needed);
/* 同锚点相邻链建议：同一锚点骨、同一分组（规则）的兄弟链按象限 + 叉积的角度次序（权威空间 XZ 平面，自 +X 向 +Z，
 * 平局按链号）首尾相接。只返回建议，不改上下文。需已分组。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_suggest_x2_links(const MiyuraRigContext* ctx, const MiyuraRigX2SuggestOptions* opts,
                                                            MiyuraRigX2Link* out, size_t cap, size_t* needed);
/* 已构建且启用 X2 时：读出本库测得的 rest_distance 数组（米，按连接顺序逐对拼接） */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_x2_rest_distances(const MiyuraRigContext* ctx, float* out, size_t cap,
                                                                 size_t* needed);

/* ---- X4 扩展碰撞原语（与 MiyuraRigColliderPrim 完全独立，后者布局不变） ---- */
#define MIYURA_RIG_X4_TAPERED_CAPSULE  1u  /* bone_a/point_a 为 A 端，bone_b/point_b 为 B 端，radius_a / radius_b 为两端半径 */
#define MIYURA_RIG_X4_INNER_SPHERE     2u  /* point_a 球心，radius_a；bone_b / point_b / radius_b 忽略 */
#define MIYURA_RIG_X4_INNER_CAPSULE    3u  /* A、B 两端点，radius_a；radius_b 忽略 */
#define MIYURA_RIG_X4_BOUND_PLANE      4u  /* point_a 参考点，point_b 法向（库归一化），radius_a 裕量；bone_b / radius_b 忽略 */
#define MIYURA_RIG_X4_FLAG_APPLY_IN_SEGMENT  1u  /* 同时参与线段碰撞（需所在链属于群组管线） */
#define MIYURA_RIG_X4_FLAG_SECONDARY_LAYER   2u
/* bone_a / bone_b = MIYURA_RIG_BONE_NONE 表示世界绑定（点按宿主世界空间换算，其余为所附骨骼的局部量）。
 * 摩擦：friction / tangential_friction 由各链预设 extensions.x4 给出（不在此结构里）。 */
typedef struct MiyuraRigX4Prim {
    uint32_t kind;
    uint32_t bone_a;
    uint32_t bone_b;
    uint32_t group;          /* 0..15 或 MIYURA_RIG_GROUP_UNSPECIFIED */
    uint32_t ignore_mask;    /* 16 位；group = UNSPECIFIED 时忽略 */
    uint32_t flags;
    double   radius_a;
    double   radius_b;
    double   point_a[3];
    double   point_b[3];
} MiyuraRigX4Prim;

/* 整体替换 X4 原语声明（count = 0 清空）。需已载入骨架。成功使已构建模型作废。
 * 绑骨端点（bone != BONE_NONE）的坐标与对应半径按 unit_scale * armature_scale 换算；世界绑定端点只乘 unit_scale。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_x4_prims(MiyuraRigContext* ctx, const MiyuraRigX4Prim* prims, uint32_t count,
                                                        MiyuraRigError* err);
/* 某条链（发现序）按“与普通原语相同的链组 / 掩码 / 所附骨规则”（取最近一次 select_colliders 的选项）选中的原语下标，
 * 升序。不截断。需已分组。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_x4_selection(const MiyuraRigContext* ctx, uint32_t chain, uint32_t* out,
                                                            size_t cap, size_t* needed);

/* [1.5 G11] 自动内含形状：为链 chain（发现序）生成一个只属于本链的 X4 内含球（kind 2）或沿世界向上轴拉长的内含胶囊（kind 3），
 * 绑在链的锚点骨（无锚点时取外部父骨）上，包住全链静止节点（含根）再加 margin（权威米，[0, 1]）。球心 = 节点包围盒中心；
 * 胶囊轴过该中心、沿体型向上轴（未分类时权威 +Y），两端取节点在轴上投影的极值，半径 = 节点到轴的最大距离 + margin。
 * 重复调用替换本链上一次生成的形状；CLEAR 只删除。生成的形状不受链组 / 掩码 / 所附骨规则影响，只被本链选中；
 * miyura_rig_set_x4_prims 整体替换宿主原语时保留它们。默认不生成。本链有自动内含形状时，X3 的自动包络（预设
 * extensions.x3.auto_envelope_ratio）对本链不生效（不重复自动生成包络；手填 X3 字段仍生效）。成功使已构建模型作废。 */
#define MIYURA_RIG_X4_CONTAIN_CAPSULE             1u  /* 内含胶囊（否则内含球） */
#define MIYURA_RIG_X4_CONTAIN_CLEAR               2u  /* 删除本链的自动内含形状 */
#define MIYURA_RIG_X4_CONTAIN_TERMINAL_LAST_BONE  4u  /* 节点几何按 TERMINAL_LAST_BONE 构建位 */
typedef struct MiyuraRigX4ContainmentOptions {
    uint32_t struct_size;  /* >= 16 */
    uint32_t flags;        /* MIYURA_RIG_X4_CONTAIN_* */
    float    margin;       /* 权威米，[0, 1] */
    uint32_t reserved0;    /* 须为 0 */
} MiyuraRigX4ContainmentOptions;
MIYURA_RIG_API MiyuraRigStatus miyura_rig_auto_x4_containment(MiyuraRigContext* ctx, uint32_t chain,
                                                              const MiyuraRigX4ContainmentOptions* opts, MiyuraRigError* err);
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigX4ContainmentOptions) == 16, "X4ContainmentOptions size");

MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigX2Link) == 24, "X2Link size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigX2Link, stiffness) == 16, "X2Link.stiffness");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigX2SuggestOptions) == 16, "X2SuggestOptions size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigX4Prim, radius_a) == 24, "X4Prim.radius_a");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigX4Prim) == 88, "X4Prim size");

/* ---- 结束 ---- */

/* ---- X5 每链参考骨、X10 每帧抓取目标---- */

/* ---- X5：每链参考骨（宿主输入，属拓扑：改变后须重建模型与会话，update_params 以 TOPOLOGY_MISMATCH 拒收）----
 * bones 按链发现序给出 count 个骨架骨骼下标（-1 = 该链无参考骨）；count 必须等于已发现链数（须已发现链）。
 * bones = NULL 且 count = 0：清除全部参考骨。成功后使已构建的模型作废（须重新 miyura_rig_build_model）。
 * 其余 X5 字段（translation_ratio 等 8 个）写在预设 extensions.x5 里（逐链）。参考骨非 -1 的链，其预设 blend_weight 须 > 0，
 * 反之亦然（L3 0x0022，构建时由核心校验并定位到字段 blend_weight）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_chain_reference_bones(MiyuraRigContext* ctx, const int32_t* bones,
                                                                    uint32_t count, MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_chain_reference_bones(const MiyuraRigContext* ctx, int32_t* out,
                                                                    size_t cap, size_t* needed);
/* 1.5：人形自动参考骨推导结果（按链发现序，-1 = 无推导；须已发现链，否则 *needed = 0）。
 * 构建时宿主未指定参考骨（-1）且该链预设 x5.blend_weight > 0 的链自动采用这里的骨；blend_weight 缺省 0 时不绑定。
 * 规则只看骨骼分类与体型分区（不看骨名）：挂在头区 → 头；臂区 → 上胸主骨；骨盆本身 / 腿区（裙、腰、大腿裙片）→ 骨盆；
 * 其余躯干区 → 挂接处的身体主骨；未识别人形 → 全部 -1。宿主可读出后修改再经 set_chain_reference_bones 写回。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_suggest_chain_reference_bones(const MiyuraRigContext* ctx, int32_t* out,
                                                                        size_t cap, size_t* needed);

/* ---- X10：每帧抓取目标 ----
 * X10 的 max_targets_per_frame / global_weight_scale / max_pull_distance 是实例级字段（miyura_rig_set_extension_param，
 * 单位为权威空间米；max_targets_per_frame > 0 即启用 X10，它决定会话创建时预分配的目标上限）。
 * 每帧目标按“被抓骨骼”给出：position 为宿主世界空间位置（宿主长度单位，不受 miyura_rig_set_armature_world 的缩放影响；Blender 的 float 值直接放宽成 double 即可，精确），
 * 本库按宿主约定（减原点、轴映射、乘 unit_scale）在 double 下换算并单次舍入到权威 float；max_pull_distance 为宿主长度单位
 * （-1.0f = 继承实例级值，原样传递）。目标可按任意顺序给出：本库把骨骼映射到 (模型链, 节点) 后在预分配工作区里稳定排序，结果与排序后给出逐位相同；
 * 同一节点出现两次按重复拒收（0x0122，object_index = 后出现者的原始下标，byte_offset = 先出现者的原始下标）。骨骼必须是输出骨骼、
 * 非链根骨（节点 0）、且所在链属于分阶段群组参与链集合。校验与定位同（field_code = (10<<16)|local_code 放在
 * MiyuraRigError.reserved0，object_index = 调用方原始目标数组下标，chain_index = 链发现序，node_index = 链内节点，bone_name = 骨骼名，
 * core_status = 对应核心状态码）。 */
#define MIYURA_RIG_GRAB_FLAG_SUPPRESS_PULL_VELOCITY 1u
typedef struct MiyuraRigGrabTarget {
    uint32_t bone;               /* 偏移 0：骨架骨骼下标 */
    uint32_t flags;              /* 偏移 4：MIYURA_RIG_GRAB_FLAG_*，其余位须为 0 */
    double   position[3];        /* 偏移 8：宿主空间目标位置 */
    float    weight;             /* 偏移 32：[+0, 1] */
    float    max_pull_distance;  /* 偏移 36：宿主长度单位，-1 = 继承实例级 */
} MiyuraRigGrabTarget;
/* 设置“下一次 step_online 使用”的目标（一次性：该帧成功后消费；count = 0 清除待用目标）。失败时不改变待用目标。
 * 零堆分配。X10 未启用的会话只允许 count = 0（否则 UNSUPPORTED，reserved0 = 0x080B）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_set_grab_targets(MiyuraRigSession* sess,
                                                                   const MiyuraRigGrabTarget* targets, uint32_t count,
                                                                   MiyuraRigError* err);
/* 离线烘焙变体：同 miyura_rig_session_bake_offline，另带每帧目标扁平缓冲：targets 为 total_targets 条目标的数组，
 * 第 k 帧使用 targets[frame_offsets[k] .. frame_offsets[k] + frame_counts[k])。与逐帧 set_grab_targets + step_online 逐位一致。
 * targets 可为 NULL（total_targets = 0）；frame_offsets / frame_counts 必须非 NULL。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_session_bake_offline_grab(MiyuraRigSession* sess,
                                                                    const void* in_matrices_all,
                                                                    const void* arm_world_all,
                                                                    const MiyuraRigFrameInfo* frame_infos,
                                                                    uint32_t n_frames,
                                                                    const MiyuraRigGrabTarget* targets,
                                                                    uint32_t total_targets,
                                                                    const uint32_t* frame_offsets,
                                                                    const uint32_t* frame_counts,
                                                                    float* out_local_quats_all,
                                                                    float* out_local_pos_all,
                                                                    MiyuraRigFrameStats* out_stats,
                                                                    MiyuraRigError* err);
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigGrabTarget, position) == 8, "GrabTarget.position");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigGrabTarget, weight) == 32, "GrabTarget.weight");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigGrabTarget, max_pull_distance) == 36, "GrabTarget.max_pull_distance");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigGrabTarget) == 40, "GrabTarget size");

/* ---- 结束 ---- */

/* ---- 预设编辑与界面文本---- */

/* 界面文本新增字段：参数的中文显示名与中文分组名（miyura_rig_get_param_text 的 field）；
 * 预设的中文显示名（miyura_rig_get_preset_text 的 field；预设 JSON 可选键 "label"，缺省时回落预设名）。 */
#define MIYURA_RIG_PARAM_TEXT_LABEL_ZH        4u  /* 参数中文显示名（全部参数两两不重名） */
#define MIYURA_RIG_PARAM_TEXT_GROUP_LABEL_ZH  5u  /* 中文分组名；扩展参数按扩展分组（同 ui_group 内由 ui_order / 100 区分） */
#define MIYURA_RIG_PRESET_TEXT_LABEL_ZH       3u
/* 参数元数据 flags 新增位：实例级扩展字段（不在预设里，应经 miyura_rig_set_extension_param 设置；
 * miyura_rig_set_preset_param / get_preset_param 对它报错）。 */
#define MIYURA_RIG_PARAM_FLAG_INSTANCE  16u
/* miyura_rig_get_preset_param 的 flags 输出位 */
#define MIYURA_RIG_PRESET_PARAM_FLAG_NONCONST  1u  /* 逐节点曲线不是常数：返回的是 t = 0 处的值 */
#define MIYURA_RIG_PRESET_PARAM_FLAG_UNSET     2u  /* 预设里没给出（扩展字段 / 湍流块）：返回的是中性值 */
#define MIYURA_RIG_PRESET_PARAM_FLAG_LOSSY     4u  /* 值无法用 float 精确表示（湍流种子 > 2^24） */

/* 修改第 preset_index 个预设里的一个参数。name 为参数元数据名（MIYURA_RIG_PARAM_TEXT_NAME，含 "hinge_min[0]"、
 * "wind.seed"、"x5.blend_weight"）。values 为 count 个 float：
 *   - 链级 / 湍流 / 逐链标量：count = 1；逐节点曲线：count = 1，设为常数曲线（原有关键点曲线被替换）；
 *   - 多分量逐链扩展字段（X3 envelope_center_offset / plane_normal、X6 direction）：count = 分量数，
 *     或 count = 1 只改分量 0（其余分量保持原值；字段此前未给出则取中性值）；
 *   - 整数字段（collision_mode、wind.seed、整数扩展字段）须为整数值；wind.seed 上限 2^24（float 精确范围）。
 * 取值范围与报错同预设 JSON 载入（MiyuraRigError.code 同名码，path 为 "/presets/<下标>/<段>/<字段>"；铰链逐点 min <= max）。
 * 此前未给出的扩展 / 湍流块会被创建（扩展写入 extensions.xN，湍流块其余字段取中性值）。实例级扩展字段 -> SCHEMA +
 * MIYURA_RIG_CODE_EXT_INSTANCE_FIELD（应走 miyura_rig_set_extension_param）；未知名 -> NOT_FOUND；下标越界 -> INVALID_ARGUMENT。
 * 失败不改动预设。成功后与 miyura_rig_load_presets 同一契约：此前构建过则按原选项自动重新分组 / 选择 / 预检 / 构建，
 * 使随后的 miyura_rig_session_update_params 直接生效（拓扑字段改动则按其规则返回 TOPOLOGY_MISMATCH）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_preset_param(MiyuraRigContext* ctx, uint32_t preset_index,
                                                           const char* name, size_t name_len, const float* values,
                                                           uint32_t count, MiyuraRigError* err);
/* 读出当前值。*count 为分量数（cap 不足 -> BUFFER_TOO_SMALL，*count 仍给出）；flags 见上（可为 NULL）。
 * 曲线非常数时返回 t = 0 处的值并置 NONCONST；未给出的扩展字段 / 湍流块返回中性值并置 UNSET。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_preset_param(const MiyuraRigContext* ctx, uint32_t preset_index,
                                                           const char* name, size_t name_len, float* out, uint32_t cap,
                                                           uint32_t* count, uint32_t* flags);
/* 把当前预设集合导出为 schema_version 1 的紧凑 JSON（字段与浮点文本确定性；浮点按能逐位往返的最短十进制，整数字段按整数写）。
 * 先传 buf = NULL 取 *needed（不含结尾 NUL），再传 cap >= needed + 1 的缓冲。export -> load_presets 往返后逐位一致。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_export_presets(const MiyuraRigContext* ctx, char* buf, size_t cap,
                                                         size_t* needed);

/* ---- 结束 ---- */

/* ---- 世界空间定向碰撞体与按预设 X2 自动连携 ---- */

#define MIYURA_RIG_WORLD_COLLIDER_AUTO     0u
#define MIYURA_RIG_WORLD_COLLIDER_SPHERE   1u
#define MIYURA_RIG_WORLD_COLLIDER_CAPSULE  2u
#define MIYURA_RIG_WORLD_COLLIDER_BOX      5u

/* MiyuraRigWorldColliderPrim.flags（1.5）：其余位须为 0。
 * LAYER_SECONDARY：拆出的球 / 胶囊进核心二级环境碰撞体 secondary_env_colliders（场景家具 / 地形），
 * 只在会话逐链帧标志 ENABLE_SECONDARY_ENV 打开时参与碰撞；不置位为主层（角色身体，默认）。
 * 选择规则（组 / 掩码 / 距离）与主层相同；二级层不参与 ROOT_EXIT、节点排除掩码与起始节点（核心按 0）。 */
#define MIYURA_RIG_COLLIDER_LAYER_SECONDARY 1u

/* 世界空间定向碰撞体原语（纯值类型，不含 struct_size，供 miyura_rig_add_world_collider_prims 批量追加）。
 * world_matrix 与 ref_bone_world 均按 conv.matrix_order 解析；ref_bone_world 全零时取骨静止矩阵，
 * 非全零时取给定骨骼当前世界矩阵，以保证非静止姿态下局部几何不变。按 shape_hint 与 dimensions[3]
 * 拆解为球 / 单骨胶囊阵列，同时参与点碰撞 Stage C 与线段碰撞 Stage D。 */
typedef struct MiyuraRigWorldColliderPrim {
    uint32_t bone_a;
    uint32_t group;              /* 0..15 或 MIYURA_RIG_GROUP_UNSPECIFIED */
    uint32_t ignore_mask;        /* 16 位；group = UNSPECIFIED 时忽略 */
    uint32_t source;             /* MIYURA_RIG_COLLIDER_SOURCE_*，仅记录 */
    uint32_t shape_hint;         /* MIYURA_RIG_WORLD_COLLIDER_* */
    uint32_t flags;              /* MIYURA_RIG_COLLIDER_LAYER_*（1.5）；其余位须为 0 */
    double   fallback_radius;    /* 任一维度 <= 1e-6 时回落球半径（宿主长度单位，>= 0） */
    double   dimensions[3];      /* 宿主对象空间三轴全尺寸（>= 0） */
    double   world_matrix[16];   /* 宿主世界变换（按 conv.matrix_order 解析） */
    double   ref_bone_world[16]; /* 全零时取骨静止矩阵；非全零时按 conv.matrix_order 解析骨当前世界矩阵 */
} MiyuraRigWorldColliderPrim;

MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigWorldColliderPrim, fallback_radius) == 24, "WorldColliderPrim.fallback_radius");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigWorldColliderPrim, dimensions) == 32, "WorldColliderPrim.dimensions");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigWorldColliderPrim, world_matrix) == 56, "WorldColliderPrim.world_matrix");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigWorldColliderPrim, ref_bone_world) == 184, "WorldColliderPrim.ref_bone_world");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigWorldColliderPrim) == 312, "WorldColliderPrim size");

/* 追加世界空间定向碰撞体（count = 0 直接清错返回 OK，不覆盖已有碰撞体）。
 * 须已设置宿主约定与载入骨架。全有或全无：任一项失败时不改动已有碰撞体列表与阶段状态。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_add_world_collider_prims(MiyuraRigContext* ctx,
                                                                    const MiyuraRigWorldColliderPrim* prims,
                                                                    uint32_t count,
                                                                    MiyuraRigError* err);

/* 按指定预设名自动生成相邻链 X2 横向连携并设置实例级 iteration_count（[1, 16]）。
 * 须已完成链发现与分组。若模型内无 collision_mode != 0 的可构建链，清空 X2 连接并返回 OK；
 * 否则筛选生效预设名等于 preset_name 的可构建链，按 (anchor_bone, rule_index) 分组并按 XZ 角度次序连携。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_auto_x2_for_preset(MiyuraRigContext* ctx,
                                                             const char* preset_name,
                                                             size_t preset_name_len,
                                                             const MiyuraRigX2SuggestOptions* opts,
                                                             uint32_t iteration_count,
                                                             MiyuraRigError* err);

/* ---- 结束 ---- */

/* ---- 物理刚体拓扑（PMX 模式） ---- */

/* 宿主一次交来整批物理刚体与关节后，链划分、碰撞滤波、碰撞体形状与节点半径全部取自刚体数据，不再依赖骨骼名字
 * （预设仍按命名规则分组；未命中规则的链归入默认预设）。只用几何与拓扑，不换算任何弹簧 / 阻尼 / 质量。
 *
 * 刚体语义（PMX 公开格式）：kind 0 = 跟随骨骼的静态（碰撞体），1 = 动态，2 = 动态 + 骨骼位置对齐（本库按动态处理）；
 * group 0..15；ignore_mask 16 位，位 k 置 1 表示“不与碰撞组 k 的物体碰撞”。 */
#define MIYURA_RIG_PBODY_STATIC           0u
#define MIYURA_RIG_PBODY_DYNAMIC          1u
#define MIYURA_RIG_PBODY_DYNAMIC_ALIGNED  2u
/* 形状沿用 MIYURA_RIG_SHAPE_SPHERE / CAPSULE / BOX。size（宿主长度单位，>= 0）：球 size[0] = 半径；
 * 盒 size = 三个半边长（刚体局部 x、y、z）；胶囊 size[0] = 半径，size[1] = 圆柱段长度（两端半球球心距，PMX 语义），轴沿刚体局部 Y。 */
typedef struct MiyuraRigPhysicsBody {
    uint32_t bone;                /* 偏移 0：所附骨骼下标；MIYURA_RIG_BONE_NONE = 无骨（忽略该刚体） */
    uint32_t kind;                /* 偏移 4：MIYURA_RIG_PBODY_* */
    uint32_t shape;               /* 偏移 8：MIYURA_RIG_SHAPE_SPHERE / CAPSULE / BOX */
    uint32_t group;               /* 偏移 12：0..15 */
    uint32_t ignore_mask;         /* 偏移 16：16 位 */
    uint32_t flags;               /* 偏移 20：当前须为 0 */
    double   size[3];             /* 偏移 24：见上 */
    double   world_matrix[16];    /* 偏移 48：刚体世界变换（按 conv.matrix_order 解析；缩放被忽略，尺寸由 size 给出） */
    double   ref_bone_world[16];  /* 偏移 176：全零 = 与骨静止姿态同帧（world_matrix 即静止姿态下的值）；
                                   * 非零 = 给出 world_matrix 采样时刻所附骨的世界矩阵，用来换算成静止姿态下的骨局部几何 */
} MiyuraRigPhysicsBody;

MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigPhysicsBody, size) == 24, "PhysicsBody.size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigPhysicsBody, world_matrix) == 48, "PhysicsBody.world_matrix");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigPhysicsBody, ref_bone_world) == 176, "PhysicsBody.ref_bone_world");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigPhysicsBody) == 304, "PhysicsBody size");

/* 关节只记录“连接了哪两个刚体”（下标指向 bodies 数组）。 */
typedef struct MiyuraRigPhysicsJoint {
    uint32_t body_a;
    uint32_t body_b;
} MiyuraRigPhysicsJoint;

MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigPhysicsJoint) == 8, "PhysicsJoint size");

#define MIYURA_RIG_PHYS_FLAG_NO_RADIUS_OVERRIDE    1u  /* 节点碰撞半径不取刚体尺寸，沿用预设曲线 */
#define MIYURA_RIG_PHYS_FLAG_SKIP_STATIC_COLLIDERS 2u  /* 1.4：保留静态刚体记录与动态链锚点解析，但跳过静态刚体到碰撞原语的几何转换（便于零碰撞起步或接 fit_mesh_colliders 混合替换） */

/* 设置物理刚体拓扑并进入 PMX 模式。须已设置宿主约定并载入骨架。全有或全无。
 *  - 碰撞体列表被替换（同 set_collider_prims）：每个静态刚体（kind 0、有骨）转成一个精确的碰撞原语，带 PMX 组与掩码，
 *    局部变换相对所附骨静止矩阵；球 / 胶囊精确，盒用核心盒形状（骨局部轴对齐包围盒）。盒的轴与骨局部轴对齐
 *    （容差约 1.8 度）时精确，否则取斜置盒在骨局部轴上的外接包围盒（不会漏碰，可能偏大）。之后可再调
 *    add_world_collider_prims 追加其他碰撞体。
 *  - 候选 = 动态刚体所附骨；miyura_rig_discover_chains 在 PMX 模式下只沿“两端动态刚体之间有关节”的骨骼父子边成链
 *    （没有关节的父子边断开），忽略手动增删链根。链的碰撞组 / 掩码取根节点刚体（链内不一致时置
 *    MIYURA_RIG_CHAIN_FLAG_FILTER_MIXED，仍取根的，不放宽）；动态链根与静态刚体有关节时锚点 = 该静态刚体所附骨
 *    （多个时取刚体下标最小者）；节点 i 的碰撞半径取 bones[i] 上刚体的尺寸（球 r、胶囊 r、盒最小半边长；
 *    尾端节点取末骨刚体），尺寸为 0 的节点回落预设曲线；NO_RADIUS_OVERRIDE 关闭。
 *  - 同一骨上有多个动态刚体时，取下标最小者作该骨的代表。
 * 成功使链、碰撞体选择与已构建模型作废。载入骨架或设置宿主约定会清除物理刚体拓扑。
 * 刚体世界矩阵与尺寸是宿主世界空间，只乘 unit_scale；ref_bone_world 全零且设置过 miyura_rig_set_armature_world 时，
 * 参考骨世界矩阵由建模期 arm_world（正交化旋转 + 平移）乘骨骼静止矩阵还原。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_physics_rig(MiyuraRigContext* ctx,
                                                          const MiyuraRigPhysicsBody* bodies, uint32_t body_count,
                                                          const MiyuraRigPhysicsJoint* joints, uint32_t joint_count,
                                                          uint32_t flags, MiyuraRigError* err);

/* 退出 PMX 模式（碰撞体列表保持原样，链作废，回到名字 / 候选驱动的发现）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_clear_physics_rig(MiyuraRigContext* ctx);

typedef struct MiyuraRigPhysicsRigInfo {
    uint32_t struct_size;
    uint32_t active;                  /* 1 = PMX 模式 */
    uint32_t body_count;
    uint32_t joint_count;
    uint32_t dynamic_body_count;      /* kind 1 / 2 且有骨 */
    uint32_t static_prim_count;       /* 转出的碰撞原语数（kind 0 且有骨） */
    uint32_t ignored_body_count;      /* 无骨而被忽略的刚体数 */
    uint32_t mixed_filter_chain_count;/* 已发现的链中带 FILTER_MIXED 的数目 */
    uint32_t flags;
    uint32_t reserved0;
} MiyuraRigPhysicsRigInfo;

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_physics_rig_info(const MiyuraRigContext* ctx, MiyuraRigPhysicsRigInfo* out);

/* 横向关节 -> X2 横向连携：须已发现并分组链。每个连接两个不同的可构建链、且两端骨在各自链内深度相同（>= 1）的关节
 * 给出一个节点对；同一对链上连续的深度合并为一条连接（first_depth = 起始深度，pair_count = 连续深度数）。
 * 深度不同的关节、涉及链根（深度 0）或被跳过的链的关节忽略。连接按 (chain_a, chain_b, first_depth) 升序。
 * opts 的 stiffness / max_stretch_ratio 用于每条连接（flags 忽略），iteration_count 同 auto_x2_for_preset（[1, 16]）。
 * 没有可建链使用碰撞模式或没有横向关节时，清空 X2 连接并返回 OK。须先 set_physics_rig（否则 WRONG_STATE）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_physics_rig_auto_x2(MiyuraRigContext* ctx,
                                                              const MiyuraRigX2SuggestOptions* opts,
                                                              uint32_t iteration_count, MiyuraRigError* err);

/* ---- 结束 ---- */

/* ---- 蒙皮网格拟合身体碰撞体 ---- */

/* 没有刚体的模型（FBX、VRM、无刚体 PMX）只能靠手填骨骼名做身体碰撞体。宿主一次交来蒙皮网格的静止姿态顶点与
 * 顶点—骨骼权重，本库按骨骼把顶点分组，每根参与骨骼拟合一个胶囊（退化时为球），并追加进普通碰撞体列表
 * （来源 MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT，之后与手填 / PMX 静态刚体走同一套按链选择与预检）。
 * 全部计算在本库、确定性：只用比较、排序、加减乘除与 IEEE 正确舍入的 sqrt；结果与顶点输入顺序无关（逐位一致）。 */
#define MIYURA_RIG_COLLIDER_SOURCE_MESH_FIT  3u

#define MIYURA_RIG_MESHFIT_INCLUDE_PHYSICS_BONES  1u  /* 不排除物理链（候选骨、链骨）及其子孙 */
#define MIYURA_RIG_MESHFIT_KEEP_SHORT_BONES       2u  /* 不排除短骨 / 宿主标记的末端骨 */
/* [1.5 G11] 肢体主骨（臂区 / 腿区离中线）近半段与远半段截面分位数半径（radius_quantile）之比 >= 1.25 时，改出 X4 渐细胶囊
 * （kind 1，两端半径各取半段分位数）替代等半径胶囊：不进普通碰撞体列表，存进 X4 原语（set_x4_prims 替换时保留），
 * 按普通原语同一套链组 / 掩码 / 所附骨规则选择。结果条目 status 仍为 FITTED，radius = 近端半径，reserved0 = 1。默认关。 */
#define MIYURA_RIG_MESHFIT_TAPERED_LIMBS          4u

/* 输入（建模期一次性）。positions：[vertex_count x 3]，元素类型按宿主约定，宿主空间须与载入骨架时的骨骼位置一致
 * （按约定的轴映射 / 单位 / 参考原点换算）。顶点的主骨骼二选一：
 *  - primary_bone 非空：每顶点一个骨骼下标（MIYURA_RIG_BONE_NONE 或越界 = 该顶点不参与），权重视为 1；
 *  - 否则 weight_offsets / weight_bones / weights 为 CSR 展开：顶点 v 的条目为 [weight_offsets[v], weight_offsets[v+1])，
 *    取权重最大者（平局取骨骼下标小者）；权重非有限或 <= 0、骨骼 BONE_NONE / 越界的条目忽略；
 *    最大权重 < options.min_weight 的顶点不参与。weight_offsets 须单调不减，数组长度为 weight_offsets[vertex_count]。 */
typedef struct MiyuraRigMeshFitInput {
    uint32_t        struct_size;      /* 偏移 0 */
    uint32_t        vertex_count;
    const void*     positions;
    const uint32_t* primary_bone;
    const uint32_t* weight_offsets;
    const uint32_t* weight_bones;
    const float*    weights;
    /* 尾部追加（sizeof 56；旧调用方 struct_size = 48 仍有效）：每顶点所属网格编号，可为 NULL。struct_size >= 56 且非空时，
     * 库在通用骨架分类有效时按（网格 x 宿主身体骨）剔除被次级 / 非身体骨蒙皮主导的顶点（该网格里主骨为非身体骨的顶点占比 >= 0.25
     * 的桶，其顶点不参与宿主骨拟合；剔除后顶点数 < min_vertices 或留存不足 1/16 的骨整骨恢复），避免头发 / 衣物网格污染身体碰撞体。
     * 为 NULL 或 struct_size < 56 时不过滤，结果与旧版逐位一致。编号只作分组键，不要求连续，顶点顺序不影响结果。 */
    const uint32_t* mesh_ids;
} MiyuraRigMeshFitInput;
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigMeshFitInput, mesh_ids) == 48, "MeshFitInput.mesh_ids");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigMeshFitInput) == 56, "MeshFitInput size");

/* 选项。用 miyura_rig_mesh_fit_options_default 取默认值再改。长度一律为权威单位（米）。 */
typedef struct MiyuraRigMeshFitOptions {
    uint32_t struct_size;       /* 偏移 0 */
    uint32_t flags;             /* MIYURA_RIG_MESHFIT_* */
    uint32_t min_vertices;      /* 骨骼至少分到这么多顶点才拟合；默认 12，>= 1 */
    uint32_t group;             /* 生成原语的碰撞组：0..15 或 MIYURA_RIG_GROUP_UNSPECIFIED（默认） */
    uint32_t ignore_mask;       /* 16 位；group = UNSPECIFIED 时忽略。默认 0 */
    uint32_t reserved0;         /* 须为 0 */
    float    radius_quantile;   /* 半径取横向距离的该分位数（最近秩法），(0, 1]；默认 0.75 */
    float    end_quantile;      /* 轴向 / 横向范围每端修剪的分位数，[0, 0.25]；默认 0.02 */
    float    min_weight;        /* 顶点主权重下限，[0, 1]；默认 0.35 */
    float    min_bone_length;   /* 短于此的骨（含末端标志骨）不拟合；默认 0.05 */
    float    min_radius;        /* 半径下限；默认 0.004 */
    float    radius_margin;     /* 半径后加的余量，>= 0；默认 0 */
} MiyuraRigMeshFitOptions;

MIYURA_RIG_API MiyuraRigStatus miyura_rig_mesh_fit_options_default(MiyuraRigMeshFitOptions* out);

/* 拟合并追加碰撞体。须已设置宿主约定、载入骨架并发现链（miyura_rig_discover_chains；否则 ERR_WRONG_STATE）。
 * in 可为 NULL：此时使用 miyura_rig_set_skin 已存的蒙皮（未存则 ERR_NULL_POINTER）。
 *  1. 顶点 -> 主骨骼。通用骨架分类有效（ModelState::bone_class，链发现时产出）时只拟合身体主骨：身体次要骨（手指、面部、
 *     扭转骨）的顶点并入其宿主主骨，次级与非物理骨的顶点丢弃。分类无效时回退：主骨骼属于物理排除集（已发现链的骨骼，
 *     含被跳过的链，及其子孙；候选骨本身不算）的顶点丢弃（INCLUDE_PHYSICS_BONES 关闭该排除）。
 *  2. 已有非 MESH_FIT 碰撞体引用的骨骼（bone_a / 胶囊的 bone_b）不拟合（按骨去重）。
 *  3. 骨长 < min_bone_length 或带 BONE_IS_END 的骨不拟合（KEEP_SHORT_BONES 关闭）；顶点数 < min_vertices 的骨不拟合。
 *  4. 其余骨骼拟合：轴 = 骨段（头 -> 尾）按两端修剪范围向外 / 向内取齐、并按横向范围居中；半径 = 顶点到该轴
 *     横向距离的 radius_quantile 分位数加 radius_margin，不小于 min_radius；轴向范围放不下两个半球时退化为球。
 *  5. 同时为非 PMX 刚体的可构建次级链计算节点碰撞半径：该骨蒙皮顶点到骨轴距离的中位数，截到 [0.008, 0.022] m。
 * 重复调用先清除上一次拟合追加的 MESH_FIT 原语。全有或全无；成功使碰撞体选择、预检与已构建模型作废。 */
/* 蒙皮数据（重构 0448-full 接口）：宿主在发现链之前交来蒙皮网格（与网格拟合同一输入格式，坐标为宿主骨架空间）。
 * 库深拷贝并保存；链发现的通用骨架分类与网格拟合共用。in = NULL 清除。须已载入宿主约定与骨架；骨架变化时自动清除。
 * 成功使链发现及之后的结果作废。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_skin(MiyuraRigContext* ctx, const MiyuraRigMeshFitInput* in, MiyuraRigError* err);
/* 世界向上轴（重构）：宿主 100% 知道场景的向上方向，库不再猜骨架朝向。up 是宿主骨架空间里的方向向量
 * （与 miyura_rig_set_skin 同一空间，不必归一化；库按宿主约定换算到权威空间）。例如 Blender：世界 +Z 在骨架物体局部空间里的
 * 方向。up = NULL 清除（回到默认：权威空间 +Y 向上）。零向量 / 非有限 -> ERR_INVALID_ARGUMENT 类错误（CODE_NON_FINITE_INPUT）。
 * 通用骨架分类（链发现前）用它作体型坐标系的向上轴；横向轴由骨架水平主轴确定。须已设置宿主约定；
 * 成功使骨架分类、链发现及之后的结果作废（须在 miyura_rig_discover_chains 之前调用）。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_set_world_up(MiyuraRigContext* ctx, const float up[3], MiyuraRigError* err);
MIYURA_RIG_API MiyuraRigStatus miyura_rig_fit_mesh_colliders(MiyuraRigContext* ctx, const MiyuraRigMeshFitInput* in,
                                                              const MiyuraRigMeshFitOptions* opts, MiyuraRigError* err);

#define MIYURA_RIG_MESHFIT_ST_FITTED            0u  /* 已拟合并追加 */
#define MIYURA_RIG_MESHFIT_ST_SKIPPED_EXISTING  1u  /* 该骨已有手填 / PMX / 其他来源碰撞体 */
#define MIYURA_RIG_MESHFIT_ST_SKIPPED_SHORT     2u  /* 短骨或末端标志骨 */
#define MIYURA_RIG_MESHFIT_ST_SKIPPED_FEW       3u  /* 顶点数不足 min_vertices */

/* 拟合结果条目（纯值类型，布局冻结）：每根分到至少一个有效顶点、且未因物理排除而丢弃的骨一条，按骨骼下标升序。
 * shape / radius / point_a / point_b 只对 ST_FITTED 有意义（球 shape = SPHERE，只用 point_a；胶囊 shape = CAPSULE）；
 * 坐标是骨静止矩阵局部、米。 */
typedef struct MiyuraRigMeshFitEntry {
    uint32_t bone;
    uint32_t status;        /* MIYURA_RIG_MESHFIT_ST_* */
    uint32_t vertex_count;  /* 分到该骨的有效顶点数 */
    uint32_t shape;         /* MIYURA_RIG_SHAPE_SPHERE / CAPSULE；未拟合为 0 */
    float    radius;
    float    point_a[3];
    float    point_b[3];
    uint32_t reserved0;     /* [1.5] 1 = 以 X4 渐细胶囊导出（TAPERED_LIMBS），否则 0 */
} MiyuraRigMeshFitEntry;

MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigMeshFitEntry, radius) == 16, "MeshFitEntry.radius");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigMeshFitEntry, point_a) == 20, "MeshFitEntry.point_a");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigMeshFitEntry, point_b) == 32, "MeshFitEntry.point_b");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigMeshFitEntry) == 48, "MeshFitEntry size");

typedef struct MiyuraRigMeshFitInfo {
    uint32_t struct_size;
    uint32_t valid;                 /* 1 = 有拟合结果 */
    uint32_t vertex_count;          /* 输入顶点数 */
    uint32_t used_vertex_count;     /* 分到未被排除的骨的顶点数 */
    uint32_t dropped_no_bone;       /* 无有效主骨骼 / 位置非有限 */
    uint32_t dropped_low_weight;    /* 主权重 < min_weight */
    uint32_t dropped_excluded;      /* 主骨骼在物理排除集内 */
    uint32_t fitted_count;          /* 追加的碰撞原语数（= ST_FITTED 条目数） */
    uint32_t sphere_count;
    uint32_t capsule_count;
    uint32_t skipped_existing;
    uint32_t skipped_short;
    uint32_t skipped_few;
    uint32_t reserved0;
} MiyuraRigMeshFitInfo;

MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_mesh_fit_info(const MiyuraRigContext* ctx, MiyuraRigMeshFitInfo* out);
/* 条目：先传 out = NULL 查询 needed。无结果时 needed = 0 返回 OK。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_mesh_fit_entries(const MiyuraRigContext* ctx, MiyuraRigMeshFitEntry* out,
                                                                size_t cap, size_t* needed);

/* 碰撞体列表中第 index 个原语的来源（MIYURA_RIG_COLLIDER_SOURCE_*）；越界 = ERR_INVALID_ARGUMENT，无碰撞体列表 = ERR_WRONG_STATE。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_collider_source(const MiyuraRigContext* ctx, uint32_t index, uint32_t* out);

/* ---- 结束 ---- */

/*
 * 资产 = 八键信封：bone_table 恰为碰撞骨表（bone_id 0..K-1），model 与 metadata.extensions 原样取自已构建模型；
 * editor.miyura_rig 存本库层数据（链主干骨名、外部父骨名、末端节点模式、径向滚转、每链湍流、构建位、覆盖、规则 / 预设原文）。
 * 时间适配层、运行模式、宿主约定、每帧输入不在资产里，始终由宿主提供。 */
typedef struct MiyuraRigAssetExportOptions {
    uint32_t struct_size;
    uint32_t flags;        /* MIYURA_RIG_ASSET_EXPORT_*；未登记位须为 0 */
} MiyuraRigAssetExportOptions;
#define MIYURA_RIG_ASSET_EXPORT_HEX_F32     1u  /* float_encoding = "hex_f32"（默认 "decimal_shortest"） */
#define MIYURA_RIG_ASSET_EXPORT_NO_SOURCES  2u  /* editor 区不写规则 / 预设原文 */

/* 从已构建模型（分析模式 build_model 成功，或资产模式）生成 UTF-8 文本（无 BOM；*out_len 不含结尾 0）。
 * 两段式（与其余文本输出同一约定）：buf = NULL 或 buf_size < *out_len + 1 -> ERR_BUFFER_TOO_SMALL，只写 *out_len；
 * 否则写入文本并补结尾 0、返回 OK。opt 可为 NULL。
 * 无已构建模型 -> ERR_WRONG_STATE。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_export_asset(const MiyuraRigContext* ctx, const MiyuraRigAssetExportOptions* opt,
                                                        char* buf, size_t buf_size, size_t* out_len, MiyuraRigError* err);

typedef struct MiyuraRigAssetImportOptions {
    uint32_t struct_size;
    uint32_t flags;        /* MIYURA_RIG_ASSET_IMPORT_* */
    float    rest_warn_m;  /* 静止几何偏差警告阈值（权威米），默认 1e-5 */
    float    rest_fail_m;  /* 拒收阈值（权威米），默认 1e-3 */
} MiyuraRigAssetImportOptions;
#define MIYURA_RIG_ASSET_IMPORT_ALLOW_REST_MISMATCH 1u  /* 偏差 >= rest_fail_m 也接受（只计入 rest_warn_count） */

MIYURA_RIG_API MiyuraRigStatus miyura_rig_asset_import_options_default(MiyuraRigAssetImportOptions* out);

/* 读入角色资产。前置：set_host_convention、load_skeleton（有骨架缩放时先 set_armature_world）。opt 可为 NULL（默认值）。
 * 步骤：格式校验 -> 按名字（UTF-8 逐字节）绑定宿主骨架 -> 拓扑核对 -> 在宿主骨架上重算节点静止帧并核对偏差 ->
 * 核心校验。成功后上下文进入资产模式：已构建模型 = 资产 model（原样），可直接 session_create；同时恢复 editor 区的
 * 规则 / 预设原文、手工覆盖与实例级扩展设置（不触发重新派生）。
 * 资产模式下：任何建模流程入口（载入规则 / 预设、发现链、选碰撞体、构建……）使上下文回到分析模式；
 * 由资产模式创建的会话 update_params 返回 ERR_WRONG_STATE。
 * 不支持的外来结构（二级环境碰撞体、同伴、朝向参考、bone_table 不是 0..K-1 或含未引用骨）-> ERR_UNSUPPORTED。
 * 失败原子：上下文不变；err 给出 code、path（资产内 JSON 指针）、chain_index / node_index、bone_name。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_load_asset(MiyuraRigContext* ctx, const char* data, size_t len,
                                                      const MiyuraRigAssetImportOptions* opt, MiyuraRigError* err);

typedef struct MiyuraRigAssetInfo {
    uint32_t struct_size;
    uint32_t mode;                  /* 0 = 分析模式，1 = 资产模式 */
    uint32_t profile_version;       /* 资产模式：资产记录的行为档案 */
    uint32_t created_abi_major;     /* 资产记录的核心 ABI */
    uint32_t created_abi_minor;
    uint32_t chain_count;
    uint32_t collision_bone_count;
    uint32_t output_bone_count;
    uint32_t extension_count;
    uint32_t rest_warn_count;       /* 静止几何偏差在 [warn, fail) 的项数（含 ALLOW_REST_MISMATCH 放行的） */
    float    rest_max_dev_m;
    uint32_t flags;                 /* 位 0 有绑定；位 1 有规则 / 预设原文；位 2 已恢复编辑状态；
                                       位 3 原文有 user_data / import_provenance / 其它 editor 命名空间（再导出不保留） */
    uint32_t reserved[4];
} MiyuraRigAssetInfo;
/* 资产模式之外 mode = 0，其余字段为 0。 */
MIYURA_RIG_API MiyuraRigStatus miyura_rig_get_asset_info(const MiyuraRigContext* ctx, MiyuraRigAssetInfo* out);

MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigAssetExportOptions) == 8, "AssetExportOptions size");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigAssetImportOptions) == 16, "AssetImportOptions size");
MIYURA_RIG_STATIC_ASSERT(offsetof(MiyuraRigAssetInfo, rest_max_dev_m) == 40, "AssetInfo.rest_max_dev_m");
MIYURA_RIG_STATIC_ASSERT(sizeof(MiyuraRigAssetInfo) == 64, "AssetInfo size");

/* ---- 结束 ---- */

#ifdef __cplusplus
}
#endif

#endif /* MIYURA_RIG_MIYURA_RIG_H */
