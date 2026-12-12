// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 内部错误码与错误记录。数值与 C 头文件中的 MIYURA_RIG_CODE_* 一一对应。
#pragma once
#include <cstdint>
#include <string>

namespace miyura_rig {

enum Code : uint32_t {
    CODE_NONE = 0,
    // JSON 语法 100..
    CODE_JSON_EMPTY_DOCUMENT = 100,
    CODE_JSON_UNEXPECTED_END = 101,
    CODE_JSON_UNEXPECTED_CHARACTER = 102,
    CODE_JSON_TRAILING_COMMA = 103,
    CODE_JSON_COMMENT = 104,
    CODE_JSON_DUPLICATE_KEY = 105,
    CODE_JSON_INVALID_UTF8 = 106,
    CODE_JSON_TOO_DEEP = 107,
    CODE_JSON_BAD_NUMBER = 108,
    CODE_JSON_NUMBER_OUT_OF_RANGE = 109,
    CODE_JSON_BAD_ESCAPE = 110,
    CODE_JSON_BAD_SURROGATE = 111,
    CODE_JSON_CONTROL_CHARACTER = 112,
    CODE_JSON_TRAILING_GARBAGE = 113,
    CODE_JSON_DOCUMENT_TOO_LARGE = 114,
    // 规则 / 预设校验 200..
    CODE_TYPE_MISMATCH = 200,
    CODE_MISSING_REQUIRED = 201,
    CODE_UNKNOWN_FIELD = 202,
    CODE_OUT_OF_RANGE = 203,
    CODE_BAD_ENUM = 204,
    CODE_UNSUPPORTED_SCHEMA_VERSION = 205,
    CODE_DUPLICATE_NAME = 206,
    CODE_BAD_PATTERN = 207,
    CODE_BAD_CURVE = 208,
    CODE_NEEDS_X1_EXTENSION = 209,   // 已不再产生（起 X1 已接入）；常量保留以免编号复用
    CODE_EMPTY_VALUE = 210,
    CODE_LIMIT_EXCEEDED = 211,
    CODE_HINGE_ORDER = 212,
    CODE_EXT_CONFLICT = 213,          // 同一扩展在 nodes（旧写法）与 extensions 两处同时给出
    CODE_EXT_NOT_IMPLEMENTED = 214,   // 扩展已登记但本库尚未接入
    CODE_EXT_INSTANCE_FIELD = 215,    // 实例级字段不得写在预设里
    // 调用参数 300..
    CODE_BAD_NODE_COUNT = 300,
    CODE_BAD_SEGMENT_LENGTH = 301,
    CODE_ZERO_ARC_LENGTH = 302,
    CODE_BAD_WIND_PARAM = 303,
    CODE_NOT_FOUND = 304,
    CODE_BAD_INDEX = 305,
    CODE_BAD_CURVE_ID = 306,
    CODE_BAD_TEXT_FIELD = 307,
    // 建模期（骨架 / 链 / 碰撞体 / 模型）400..
    CODE_BAD_HOST_CONVENTION = 400,   // 轴映射不是有符号置换、系数非有限等
    CODE_BAD_MATRIX = 401,            // 非有限，或底行不是 (0,0,0,1)
    CODE_NON_RIGID = 402,             // 去缩放正交化失败：退化或镜像（行列式为负）
    CODE_BAD_SKELETON = 403,          // 父下标越界、自引用、成环
    CODE_BAD_BONE_INDEX = 404,
    CODE_BAD_COLLIDER = 405,
    CODE_WRONG_STATE = 406,           // 调用次序错误：前置阶段尚未完成
    CODE_CHAIN_TOO_SHORT = 407,       // 节点数 < 2
    CODE_CHAIN_TOO_LONG = 408,        // 节点数 > 512
    CODE_TOO_MANY_CHAINS = 409,       // 链数 > 256
    CODE_NO_PRESET = 410,             // 参与构建的链没有可用预设
    CODE_ZERO_LENGTH_SEGMENT = 411,   // 链内相邻节点重合（骨段长度不足）
    CODE_CORE_REJECTED = 412,         // 核心 miyura_create 拒绝了生成的模型
    CODE_NON_FINITE_INPUT = 413,
    CODE_TOO_MANY_COLLISION_BONES = 414,
    CODE_BAD_FLAGS = 415,
    CODE_NO_CHAINS = 416,             // 构建：0 条可建链（静态 / 道具模型）
    CODE_NON_UNIFORM_SCALE = 417,     // 骨架世界矩阵非均匀缩放 / 剪切（建模期与帧级共用）
    CODE_X4_KEEP_AMBIGUOUS_PLANE = 418,  // 保持开的链选中了多于 1 个 X4 绑定平面
    CODE_X4_KEEP_X7_CONFLICT = 419,      // geom_keep 与实例启用的 X7 同时出现
    CODE_ASSET_NO_BINDING = 420,         // 资产缺 editor.miyura_rig 绑定（或格式修订号更新）
    CODE_ASSET_BONE_NOT_FOUND = 421,     // 资产里的骨名在宿主骨架中找不到
    CODE_ASSET_BONE_AMBIGUOUS = 422,     // 资产引用的骨名在宿主骨架中重名
    CODE_ASSET_TOPOLOGY_MISMATCH = 423,  // 主干骨不成父子链 / 外部父骨不是祖先 / 链数或节点数与 model 不符
    CODE_ASSET_REST_MISMATCH = 424,      // 宿主静止几何与资产 model 偏差超过拒收阈值
    CODE_BAD_CHAIN_REF = 425,            // 链间引用无效：自指、重复、成环、越界、引用未参与构建的链、超上限
    // 帧级会话 500..
    CODE_UNSUPPORTED = 500,
    CODE_BAD_SESSION_CONFIG = 501,
    CODE_BAD_FRAME_INFO = 502,
    CODE_CACHE_MISS = 503,
    CODE_TOPOLOGY_MISMATCH = 504,
    CODE_CORE_RUNTIME_ERROR = 505,
    CODE_SCALE_MISMATCH = 506,        // 帧级 arm_world 缩放与建模期声明值不一致
};

struct Error {
    uint32_t code = CODE_NONE;
    std::string path;           // JSON 指针；非 JSON 来源时为空
    uint64_t offset = 0;        // JSON 文本中的字节偏移
    uint32_t line = 0;          // 1 起始；0 表示无
    uint32_t column = 0;        // 1 起始，按字节
    int32_t object_index = -1;  // 规则 / 预设下标
    uint32_t object_kind = 0;   // 0 无 1 文档 2 规则 3 预设 4 非物理模式 5 骨骼 6 链 7 节点 8 碰撞体 9 模型 10 宿主约定
    // 建模期定位（无则 -1 / 0）
    int32_t chain_index = -1;
    int32_t node_index = -1;
    int32_t bone_index = -1;
    int32_t core_status = 0;    // 核心拒绝时的 MiyuraStatus
    // 扩展定位（追加；无则 0 / -1 / 空串）
    uint32_t field_code = 0;    // 核心 MiyuraErrorDetail.field_code
    uint32_t ext_id = 0;        // 出错扩展编号（field_code 高 16 位或预设字段所属）
    int32_t element_index = -1; // 核心 element_index（扩展数组下标等）
    int32_t preset_index = -1;  // 出错链所用预设在已载入预设中的下标
    std::string ext_key;        // 扩展键名（"x1"）
    std::string field_name;     // 扩展 / 核心字段名（能映射时）
    std::string preset_name;    // 预设名
    std::string bone_name;      // 能定位到骨骼时的名字（UTF-8）
};

enum ObjectKind : uint32_t {
    OBJ_NONE = 0, OBJ_DOCUMENT = 1, OBJ_RULE = 2, OBJ_PRESET = 3, OBJ_NON_PHYSICAL = 4,
    OBJ_BONE = 5, OBJ_CHAIN = 6, OBJ_NODE = 7, OBJ_COLLIDER = 8, OBJ_MODEL = 9, OBJ_CONVENTION = 10,
    OBJ_SESSION = 11, OBJ_FRAME = 12,
};

const char* code_message(uint32_t code);  // 静态字符串，永不为 NULL

// RFC 6901：把一个引用令牌追加到指针上
inline void pointer_append(std::string& path, const std::string& token) {
    path.push_back('/');
    for (char c : token) {
        if (c == '~') path += "~0";
        else if (c == '/') path += "~1";
        else path.push_back(c);
    }
}

}  // namespace miyura_rig
