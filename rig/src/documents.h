// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// S8A：`.miyura` 文档种类分派、预设库（miyura.preset/1）与命名规则表（miyura.namerules/1）的
// 解析校验，以及命名规则匹配（含 Unicode 15.1.0 C+S 简单大小写折叠）。
// 仅内部 C++ API；不进公开头文件。
// 种类名：miyura.asset/1、miyura.preset/1、miyura.namerules/1。
// 文档必须是无 BOM 的 UTF-8：parse_document_text 先拒 BOM 再交给 json::parse。
// 所有校验失败直接返回 false 并填写 Error，不做任何静默修补。
#pragma once
#include <cstddef>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "errors.h"
#include "json.h"
#include "miyura/miyura.h"

namespace miyura_rig {

// ---------------------------------------------------------------- 工具层错误码（600 段之外，700..）
enum DocCode : uint32_t {
    DOC_KIND_MISMATCH = 700,        // 文档种类与调用方期望不符
    DOC_UNKNOWN_SCHEMA = 701,       // schema 取值不是三种之一（含 miyura.asset/2 等）
    DOC_NOT_IMPLEMENTED = 702,      // 已不再产生（角色资产正文已实现）；编号保留以免复用
    DOC_BAD_IDENTIFIER = 703,       // id / library_id / table_id / group 字符集或长度不符
    DOC_BAD_PRESET_REF = 704,       // 命名规则 preset 引用语法非法
    DOC_UNSUPPORTED_EXTENSION = 705,// extension_id / version 不受支持（依规格）
    DOC_BOM_NOT_ALLOWED = 706,      // 文档以 UTF-8 BOM 开头
    DOC_BAD_ARRAY_LENGTH = 707,     // 定长数组长度不符（向量 3、hinge 2、矩阵 16、扩展 float[k]）
    DOC_BAD_HEX_FLOAT = 708,        // hex_f32 字符串不是可精确表示为 binary32 的 C99 十六进制浮点
    DOC_NEGATIVE_ZERO = 709,        // 拒收 -0.0f 符号位（扩展字段按其定义域，或工具层选项 reject_negative_zero）
    DOC_BAD_GLOB = 710,             // glob 以单个未转义反斜杠结尾（步骤 1）
    DOC_BAD_PATTERN_LENGTH = 711,   // pattern 标量值个数不在 1..256
    DOC_FORMAT_REVISION_TOO_NEW = 712,  // format_revision 超出加载器上限
    DOC_BAD_PARAMS_HEX = 713,       // 扩展 params 不是小写偶数长度十六进制串
    DOC_BAD_COORDINATE_SYSTEM = 714,// coordinate_system 取值与规格不符
    DOC_BAD_BONE_TABLE = 715,       // bone_id 为 MIYURA_BONE_ID_NONE 或重复
    DOC_UNSUPPORTED_PROFILE = 716,  // profile_version 不受支持
    DOC_MODEL_EXT_FIELD = 717,      // model 子树可选扩展键越界或含未登记位（Error.core_status / field_code 给出核心归类）
};

// 含 DocCode 的消息；其余转调 code_message。静态字符串，永不为 NULL。
const char* doc_code_message(uint32_t code);

// ---------------------------------------------------------------- 种类分派
enum class DocKind : uint8_t { Asset = 1, Preset = 2, NameRules = 3 };

constexpr const char* kSchemaAsset = "miyura.asset/1";
constexpr const char* kSchemaPreset = "miyura.preset/1";
constexpr const char* kSchemaNameRules = "miyura.namerules/1";

constexpr uint32_t kSupportedFormatRevision = 1;  // 预设库与命名规则表本版上限（也是唯一合法值）
constexpr size_t kMaxPresetsPerLibrary = 4096;
constexpr size_t kMaxRulesPerTable = 65536;
constexpr size_t kMaxIdLength = 64;
constexpr size_t kMaxPatternScalars = 256;

// 文本入口（三类文档共用）：拒开头的 BOM（DOC_BOM_NOT_ALLOWED），再严格 JSON 解析
// （任一对象内的重复键、非法 UTF-8 都拒收）。注意 json::parse 本身仍忽略开头 BOM（非 S8A 调用方使用），
// 文档一律经本函数进入。
bool parse_document_text(const char* data, size_t len, json::Value& out, Error& err);

// 仅读顶层 schema 决定种类。非对象 -> CODE_TYPE_MISMATCH；缺 schema -> CODE_MISSING_REQUIRED；
// schema 非字符串 -> CODE_TYPE_MISMATCH；未知取值 -> DOC_UNKNOWN_SCHEMA。
bool classify_document(const json::Value& doc, DocKind& kind, Error& err);

// 分派 + 期望种类核对。种类合法但与 expected 不同 -> DOC_KIND_MISMATCH（不会按另一种类解释）。
bool expect_document_kind(const json::Value& doc, DocKind expected, Error& err);

// ---------------------------------------------------------------- 标识符 / 引用语法
bool is_valid_identifier(std::string_view s);  // [a-z0-9._-]，1..64 字节
// "<preset_id>" 或 "<library_id>:<preset_id>"；成功时 library 在无冒号时为空。
bool parse_preset_ref(std::string_view s, std::string& library, std::string& preset_id);

// 严格 UTF-8 解码为标量值序列；非法返回 false
bool decode_scalars(std::string_view utf8, std::vector<uint32_t>& out);
// 宽松：非法字节逐字节替换为 U+FFFD（用于骨骼名）
void decode_scalars_lossy(std::string_view utf8, std::vector<uint32_t>& out);

// 解析 hex_f32 字符串：文法 -?0x(H+|H*\.H+|H+\.)p[+-]?D+。H 大小写皆可，"0x" 与 "p" 必须小写；
// 拒收前导 '+'、空白、inf、nan、8 位原始位模式；值须能在 binary32 中精确表示（含非规格化数），
// 需要舍入或越界的一律拒收。成功返回 true。
bool parse_hex_f32(std::string_view s, float& out);
// 写出唯一规范形式：零 "0x0p+0"、负零 "-0x0p+0"；其余规格化为 1.f x 2^e：可选 '-'、"0x1"、
// 小数部分非空时 '.' + 小写十六进制小数位（去尾零）、'p'、带符号且无前导零的十进制指数。
// 非规格化数也这样写（2^-149 -> "0x1p-149"）。非有限数返回 false。
bool format_hex_f32(float v, std::string& out);
// decimal_shortest 写出：binary32 最短精确往返十进制。非有限数返回 false。
bool format_decimal_f32(float v, std::string& out);

// ---------------------------------------------------------------- 预设库
enum class PresetScope : uint8_t { Chain = 0, Node = 1, Collider = 2, Extension = 3 };
enum class FloatEncoding : uint8_t { DecimalShortest = 0, HexF32 = 1 };
enum class ParamType : uint8_t { Float, Vec2, Vec3, Mat16, Uint32, FloatVec };

struct ParamValue {
    ParamType type = ParamType::Float;
    uint32_t count = 1;      // 浮点分量个数（Float 1，Vec2 2，Vec3 3，Mat16 16，FloatVec k）；Uint32 为 0
    uint32_t u = 0;          // Uint32
    float f[16] = {};        // 浮点分量（行主序）
};

struct PresetParam {
    std::string key;
    ParamValue value;
};

struct PresetEntry {
    std::string id;
    PresetScope scope = PresetScope::Chain;
    uint32_t extension_id = 0;   // scope == Extension 时有效
    uint32_t extension_version = 0;
    std::vector<PresetParam> params;     // 文档顺序
    bool has_display = false;            // display 自由键对象是否出现（内容不解释）
    const PresetParam* find(std::string_view key) const;
};

struct PresetLibrary {
    uint32_t abi_major = 0, abi_minor = 0;
    uint32_t format_revision = 0;
    std::string library_id;
    uint32_t library_revision = 0;
    FloatEncoding float_encoding = FloatEncoding::DecimalShortest;
    std::vector<PresetEntry> presets;
    int32_t find(std::string_view id) const;  // 找不到 -1
};

// “支持的扩展及其预设库可用热字段表”。默认由扩展注册表生成（rigext.h 的 make_extension_table，
// 只含已接入扩展的登记字段）；测试可注入自定义表。
struct ExtensionField {
    std::string name;
    ParamType type = ParamType::Float;  // 仅 Float / Uint32 / FloatVec 有意义
    uint32_t count = 1;                 // FloatVec 的 k
    bool has_min = false, has_max = false;
    float min = 0.0f, max = 0.0f;       // Float / FloatVec 分量的闭区间；Uint32 以 (uint32)min/max 解释
    bool reject_neg_zero = false;       // 本字段拒收 -0.0f（等；与 PresetLoadOptions::reject_negative_zero 取或）
};
struct ExtensionSpec {
    uint32_t extension_id = 0;
    uint32_t version = 0;
    std::vector<ExtensionField> fields;
};
struct ExtensionTable {
    std::vector<ExtensionSpec> specs;
    const ExtensionSpec* find(uint32_t id, uint32_t version) const;
};

struct PresetLoadOptions {
    // 支持的扩展表；nullptr = 用注册表生成的默认表（未接入的扩展、未知 id / 版本一律按“不支持”拒收）。
    const ExtensionTable* extensions = nullptr;
    // 工具层的额外选项（规格不规定）：对所有字段拒收 -0.0f 符号位，默认关闭。
    // 规格行为：核心字段按数值比较校验，允许 -0.0f；扩展字段按各扩展的单元素定义域，
    // 由 ExtensionField::reject_neg_zero 表达（如 X4 friction 拒收 -0.0f），无另外的负零规则。
    bool reject_negative_zero = false;
};

// 完整校验。先做种类分派：不是预设库 -> DOC_KIND_MISMATCH 或 DOC_UNKNOWN_SCHEMA 等。
bool load_preset_library(const json::Value& doc, PresetLibrary& out, Error& err,
                         const PresetLoadOptions& opt = PresetLoadOptions());

// ---------------------------------------------------------------- 命名规则表
enum class NamePatternKind : uint8_t { Exact = 0, Prefix = 1, Suffix = 2, Glob = 3 };

struct GlobToken {
    enum Kind : uint8_t { Literal = 0, Star = 1, Any = 2 };
    Kind kind = Literal;
    uint32_t cp = 0;  // Literal：字面标量值（case_sensitive == false 时已折叠）
};

struct NameRule {
    std::string id;
    std::string pattern;               // 原文 UTF-8
    NamePatternKind kind = NamePatternKind::Exact;
    bool case_sensitive = true;
    std::string group;
    bool has_preset = false;
    std::string preset;                // 原文
    std::string preset_library;        // 无冒号时为空
    std::string preset_id;
    bool has_display = false;
    std::vector<GlobToken> tokens;     // 步骤 1 的产物（Glob 外的类型全为 Literal）；必要时已折叠
};

struct NameRuleTable {
    uint32_t abi_major = 0, abi_minor = 0;
    uint32_t format_revision = 0;
    std::string table_id;
    uint32_t table_revision = 0;
    std::vector<NameRule> rules;
};

bool load_name_rules(const json::Value& doc, NameRuleTable& out, Error& err);

struct NameRuleMatch {
    bool assigned = false;       // false = 未分配
    int32_t rule_index = -1;
};

// 单条规则与（已解码的）骨骼名标量序列匹配。folded_name 必须是 name 逐标量 case_fold_cs 的结果
// （规则 case_sensitive == true 时不使用它）。
bool name_rule_matches(const NameRule& r, const std::vector<uint32_t>& name,
                       const std::vector<uint32_t>& folded_name);

// 首命中（rules 下标升序）。骨骼名非法 UTF-8 的字节逐字节按 U+FFFD 处理。
NameRuleMatch match_name_rules(const NameRuleTable& t, std::string_view bone_name_utf8);
NameRuleMatch match_name_rules_cps(const NameRuleTable& t, const std::vector<uint32_t>& name_cps);

// glob 匹配（记号序列 vs 标量序列）。双指针 + 最近星号回退：最坏时间 O(|tokens|·|s|)，
// 额外空间 O(1)，无指数回溯（回退只记最近一个星号，前面的星号一旦被越过即“已定”）。
bool glob_match(const std::vector<GlobToken>& tokens, const std::vector<uint32_t>& s);

// ---------------------------------------------------------------- 角色资产

// model 子树的持有者：MiyuraModelDesc 及其全部指针指向的数组。禁止拷贝（内部指针指向自己的缓冲区），可移动。
struct AssetModel {
    std::vector<MiyuraChainDesc> chains;
    std::vector<MiyuraNodeDesc> nodes;               // 全部链的非根节点，按链序连接
    std::vector<MiyuraCompanionRef> companions;      // 全部节点的同伴，按节点序连接
    std::vector<MiyuraStaticCollider> colliders;     // 每链：主碰撞体，再二级环境碰撞体
    // model 子树的可选扩展键（缺键与 0 等价）。chain_flags / retention_k 与 chains 同序；
    // min_node / ref_flags 与 colliders 同序。relink 时长度不足的按 0 补齐。
    std::vector<uint32_t> chain_flags;
    std::vector<uint32_t> retention_k;
    std::vector<uint8_t> min_node;
    std::vector<uint8_t> ref_flags;
    std::vector<uint64_t> node_mask;  // 节点排除掩码（与 colliders 同序）
    // 扩展键全为 0 时 desc 指向 152 字节的 chains（与本条生效前逐字节相同）；否则指向 200 字节的 chains_ex
    std::vector<MiyuraChainDescEx> chains_ex;
    MiyuraModelDesc desc{};
    AssetModel() = default;
    AssetModel(const AssetModel&) = delete;
    AssetModel& operator=(const AssetModel&) = delete;
    AssetModel(AssetModel&&) = default;
    AssetModel& operator=(AssetModel&&) = default;
    // 由 chains[].node_count / *_collider_count 与 nodes[].companion_count 重建全部指针（读取器内部使用）
    void relink();
};

struct AssetBone {
    uint32_t bone_id = 0;
    std::string name;
};

struct AssetExtension {
    uint32_t extension_id = 0;
    uint32_t version = 0;
    std::vector<uint8_t> params;
};

struct AssetDocument {
    uint32_t abi_major = 0, abi_minor = 0;
    uint32_t profile_version = 0;
    std::vector<AssetExtension> extensions;
    uint32_t migration_history_count = 0;   // 元素键清单随延后：只检查是数组，不检查元素
    bool has_import_provenance = false;     // 自由键对象：只检查是对象，内容不保留
    bool has_editor = false, has_user_data = false;
    json::Value editor;                     // 读入时保留的 editor 子树（has_editor 时为对象）
    std::string editor_json;                // 写出：非空时原样写成顶层 editor 的值（须是合法 JSON 对象文本）
    FloatEncoding float_encoding = FloatEncoding::DecimalShortest;
    std::vector<AssetBone> bones;
    AssetModel model;
};

// 读取八键信封与 model 子树。顶层、metadata、coordinate_system、bone_table[]、model 子树
// 一律拒收未知键；editor / user_data / import_provenance 为自由键对象。返回 true 时 out 完整可用。
// 读入的 model 尚未经核心校验：调用方必须再交给 validate_asset_document（miyura_validate_config）。
bool load_asset_document(const json::Value& doc, AssetDocument& out, Error& err);

// 文本入口：parse_document_text（拒 BOM、拒重复键）+ load_asset_document。
bool load_asset_text(const char* data, size_t len, AssetDocument& out, Error& err);

// 只写 model 子树：{"chains":[...]}。按键名与 float_encoding 写出；紧凑 JSON、键序固定。
// 省略 struct_size / reserved* / 指针与计数字段；nodes 只含非根节点。指针与计数不一致、非有限浮点时返回 false。
bool write_model_json(const MiyuraModelDesc& model, FloatEncoding enc, std::string& out);
// 写整份角色资产（metadata.migration_history 恒为 []；user_data / import_provenance 不写出；editor 只在 editor_json
// 非空时原样写出）。
// JSON 字符串字面量（带引号）追加到 out；t 不是合法 UTF-8 时返回 false。
bool append_json_string(std::string& out, const std::string& t);
bool write_asset_document(const AssetDocument& doc, std::string& out);

// 用资产文档与调用方给出的时间适配层、运行模式组装 MiyuraInstanceConfig（时间适配层不在信封内）。
// sel_storage 持有扩展选择数组；返回的配置的指针指向 doc 与 sel_storage，二者须比配置活得久。
void make_asset_config(const AssetDocument& doc, const MiyuraTimeAdapterConfig& time_adapter, uint32_t run_mode,
                       std::vector<MiyuraExtensionSelection>& sel_storage, MiyuraInstanceConfig& cfg);
// 把读入的资产交给 miyura_validate_config。
MiyuraStatus validate_asset_document(const AssetDocument& doc, const MiyuraTimeAdapterConfig& time_adapter,
                                     uint32_t run_mode, MiyuraErrorDetail* detail);

}  // namespace miyura_rig
