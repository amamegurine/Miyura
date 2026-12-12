// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#pragma once

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <utility>
#include <cstdio>
#include <cstring>
#include <memory>
#include <string>
#include <unordered_map>
#include <vector>

#include "miyura_rig/miyura_rig.h"

namespace MiyuraHost {

// ------------------------------------------------------------------ 错误
struct RigFailure {
    MiyuraRigStatus status = MIYURA_RIG_OK;
    uint32_t code = 0;
    int32_t chain = -1;
    int32_t node = -1;
    int64_t frame = -1;
    std::string message;   // rig 给出的静态英文说明，或本层补充说明
    std::string path;      // JSON 指针（若有）
    std::string boneName;  // 能定位到骨骼时的名字
    bool Ok() const { return status == MIYURA_RIG_OK; }
    std::string Describe() const {
        char head[96];
        std::snprintf(head, sizeof head, "rig status %d code %u", static_cast<int>(status), static_cast<unsigned>(code));
        std::string s = head;
        if (!message.empty()) s += ": " + message;
        if (!path.empty()) s += " @" + path;
        if (!boneName.empty()) s += " bone=" + boneName;
        if (chain >= 0) s += " chain=" + std::to_string(chain);
        if (node >= 0) s += " node=" + std::to_string(node);
        if (frame >= 0) s += " frame=" + std::to_string(frame);
        return s;
    }
};

inline MiyuraRigError NewError() {
    MiyuraRigError e;
    std::memset(&e, 0, sizeof e);
    e.struct_size = sizeof e;
    e.frame_index = -1;
    return e;
}

inline RigFailure MakeFailure(MiyuraRigStatus st, const MiyuraRigError& e) {
    RigFailure f;
    f.status = st;
    f.code = e.code;
    f.chain = e.chain_index;
    f.node = e.node_index;
    f.frame = e.frame_index;
    if (e.message) f.message = e.message;
    f.path = e.path;
    f.boneName = e.bone_name;
    return f;
}

inline RigFailure MakeFailure(MiyuraRigStatus st, const char* msg) {
    RigFailure f;
    f.status = st;
    if (msg) f.message = msg;
    return f;
}

// ------------------------------------------------------------------ 参数元数据 -> 界面分组
struct ParamMeta {
    uint32_t index = 0;
    MiyuraRigParamInfo info{};
    std::string name, unit, group;
    bool Pending() const { return (info.flags & MIYURA_RIG_PARAM_FLAG_PENDING_EXTENSION) != 0; }
    bool Extension() const { return info.scope == MIYURA_RIG_PARAM_SCOPE_EXTENSION; }
    // 界面层级：扩展参数一律放进 advanced（界面分组 "extensions"），其余按 rig 元数据
    uint32_t UiTier() const { return Extension() ? static_cast<uint32_t>(MIYURA_RIG_PARAM_TIER_ADVANCED) : info.tier; }
    bool Advanced() const { return UiTier() == MIYURA_RIG_PARAM_TIER_ADVANCED; }
};

inline std::string QueryParamText(uint32_t index, uint32_t field) {
    size_t need = 0;
    miyura_rig_get_param_text(index, field, nullptr, 0, &need);
    std::string s(need + 1, '\0');
    if (miyura_rig_get_param_text(index, field, &s[0], s.size(), &need) != MIYURA_RIG_OK) return std::string();
    s.resize(need);
    return s;
}

// 一次性读取全部参数元数据（不手写参数清单）
inline std::vector<ParamMeta> LoadParamMeta() {
    std::vector<ParamMeta> out;
    const uint32_t n = miyura_rig_param_count();
    out.reserve(n);
    for (uint32_t i = 0; i < n; ++i) {
        ParamMeta m;
        m.index = i;
        m.info.struct_size = sizeof m.info;
        if (miyura_rig_get_param_info(i, &m.info) != MIYURA_RIG_OK) continue;
        m.name = QueryParamText(i, MIYURA_RIG_PARAM_TEXT_NAME);
        m.unit = QueryParamText(i, MIYURA_RIG_PARAM_TEXT_UNIT);
        m.group = QueryParamText(i, MIYURA_RIG_PARAM_TEXT_UI_GROUP);
        out.push_back(std::move(m));
    }
    return out;
}

struct ParamGroup {
    uint32_t tier = 0;     // MIYURA_RIG_PARAM_TIER_*
    uint32_t uiGroup = 0;  // 界面分组序号
    std::string name;
    std::vector<uint32_t> items;  // 下标指向 meta 数组，组内按 ui_order（平局取原下标）升序
};

// 取某一显示层级的全部分组，分组按 ui_group 升序。basic 默认展开、advanced 折叠由界面层决定。
inline std::vector<ParamGroup> BuildParamLayout(const std::vector<ParamMeta>& meta, uint32_t tier) {
    std::vector<ParamGroup> groups;
    for (size_t i = 0; i < meta.size(); ++i) {
        const ParamMeta& m = meta[i];
        if (m.UiTier() != tier) continue;
        ParamGroup* g = nullptr;
        for (ParamGroup& x : groups)
            if (x.uiGroup == m.info.ui_group) { g = &x; break; }
        if (!g) {
            groups.emplace_back();
            g = &groups.back();
            g->tier = tier;
            g->uiGroup = m.info.ui_group;
            g->name = m.group;
        }
        g->items.push_back(static_cast<uint32_t>(i));
    }
    // 小规模稳定插入排序，避免引入额外依赖
    for (size_t a = 1; a < groups.size(); ++a)
        for (size_t b = a; b > 0 && groups[b].uiGroup < groups[b - 1].uiGroup; --b) std::swap(groups[b], groups[b - 1]);
    for (ParamGroup& g : groups)
        for (size_t a = 1; a < g.items.size(); ++a)
            for (size_t b = a; b > 0; --b) {
                const ParamMeta& p = meta[g.items[b]];
                const ParamMeta& q = meta[g.items[b - 1]];
                if (p.info.ui_order < q.info.ui_order || (p.info.ui_order == q.info.ui_order && p.index < q.index))
                    std::swap(g.items[b], g.items[b - 1]);
                else
                    break;
            }
    return groups;
}

// 参数写进预设 JSON 的位置：section 为 chain / nodes / wind；arrayIndex >= 0 表示数组元素（如 hinge_min[0]）
struct JsonTarget {
    bool valid = false;
    std::string section, key;
    std::string sub;  // 扩展参数：extensions.<sub>.<key>（如 extensions.x5.blend_weight）；其余为空
    int arrayIndex = -1;
};

inline JsonTarget ResolveJsonTarget(const ParamMeta& m) {
    JsonTarget t;
    switch (m.info.scope) {
        case MIYURA_RIG_PARAM_SCOPE_CHAIN: t.section = "chain"; break;
        case MIYURA_RIG_PARAM_SCOPE_NODE_CURVE: t.section = "nodes"; break;
        case MIYURA_RIG_PARAM_SCOPE_WIND: t.section = "wind"; break;
        case MIYURA_RIG_PARAM_SCOPE_EXTENSION: t.section = "extensions"; break;
        default: return t;
    }
    if (m.Pending()) return t;
    std::string k = m.name;
    if (m.info.scope == MIYURA_RIG_PARAM_SCOPE_EXTENSION) {
        const size_t dot = k.find('.');
        if (dot == std::string::npos) return t;  // 名字不带扩展键前缀：无法定位，不写入
        t.sub = k.substr(0, dot);
        k = k.substr(dot + 1);
    }
    if (m.info.scope == MIYURA_RIG_PARAM_SCOPE_WIND && k.compare(0, 5, "wind.") == 0) k = k.substr(5);
    const size_t br = k.find('[');
    if (br != std::string::npos) {
        t.arrayIndex = std::atoi(k.c_str() + br + 1);
        k.resize(br);
    }
    t.key = k;
    t.valid = true;
    return t;
}

// ------------------------------------------------------------------ 缓冲尺寸（按会话查询到的尺寸预分配）
struct BufferPlan {
    size_t inMatrixDoubles = 0;  // [骨骼数 x 16]
    size_t armWorldDoubles = 16;
    size_t outQuatFloats = 0;    // [输出槽位数 x 4]
    size_t outPosFloats = 0;     // [输出槽位数 x 3]（第一版不取位置，仅供需要时使用）
    static BufferPlan From(const MiyuraRigSessionInfo& si) {
        BufferPlan p;
        p.inMatrixDoubles = static_cast<size_t>(si.skeleton_bone_count) * 16u;
        p.outQuatFloats = static_cast<size_t>(si.output_bone_count) * 4u;
        p.outPosFloats = static_cast<size_t>(si.output_bone_count) * 3u;
        return p;
    }
};

// ------------------------------------------------------------------ 槽位映射
// 输出槽位 -> 骨骼；并给出“写回顺序表”：槽位骨 + 随动骨（槽位骨的非槽位后代）按骨骼下标升序（父先于子）。
// UE 参考骨架的父下标总小于子下标，因此升序即父先于子；不满足时 ok = false。
struct SlotOp {
    uint32_t bone = 0;
    int32_t slot = -1;       // 输出槽位；-1 表示随动骨（保持局部变换，只随父骨重算分量空间）
    int32_t parentOp = -1;   // 父骨在本表中的下标；-1 表示父骨不在表里（取姿态里现成的分量空间变换）
    int32_t parentBone = -1;
};
struct SlotPlan {
    bool ok = true;
    std::vector<SlotOp> ops;
};

inline SlotPlan BuildSlotPlan(const std::vector<uint32_t>& outputBones, const std::vector<int32_t>& parents) {
    SlotPlan plan;
    const size_t n = parents.size();
    std::vector<int32_t> slotOf(n, -1);
    for (size_t s = 0; s < outputBones.size(); ++s) {
        if (outputBones[s] >= n || slotOf[outputBones[s]] >= 0) {
            plan.ok = false;
            return plan;
        }
        slotOf[outputBones[s]] = static_cast<int32_t>(s);
    }
    std::vector<int32_t> opOf(n, -1);
    for (size_t b = 0; b < n; ++b) {
        const int32_t p = parents[b];
        if (p >= static_cast<int32_t>(b)) {  // 父下标不小于子下标：不满足升序即父先于子
            plan.ok = false;
            return plan;
        }
        const bool isSlot = slotOf[b] >= 0;
        const bool follower = !isSlot && p >= 0 && opOf[static_cast<size_t>(p)] >= 0;
        if (!isSlot && !follower) continue;
        SlotOp op;
        op.bone = static_cast<uint32_t>(b);
        op.slot = slotOf[b];
        op.parentBone = p;
        op.parentOp = p >= 0 ? opOf[static_cast<size_t>(p)] : -1;
        opOf[b] = static_cast<int32_t>(plan.ops.size());
        plan.ops.push_back(op);
    }
    return plan;
}

// 骨段尾点：取下标最小的子骨的头位置；没有子骨则尾 = 头，并给末端标志。heads / tails 为 [n x 3]。
inline void FillTails(const std::vector<int32_t>& parents, const std::vector<double>& heads, std::vector<double>& tails,
                      std::vector<uint32_t>& flags) {
    const size_t n = parents.size();
    tails = heads;
    flags.assign(n, 0u);
    std::vector<int32_t> firstChild(n, -1);
    for (size_t b = 0; b < n; ++b) {
        const int32_t p = parents[b];
        if (p >= 0 && static_cast<size_t>(p) < n && firstChild[static_cast<size_t>(p)] < 0)
            firstChild[static_cast<size_t>(p)] = static_cast<int32_t>(b);
    }
    for (size_t b = 0; b < n; ++b) {
        if (firstChild[b] < 0) {
            flags[b] |= MIYURA_RIG_BONE_IS_END;
        } else {
            const size_t c = static_cast<size_t>(firstChild[b]);
            for (int k = 0; k < 3; ++k) tails[3 * b + static_cast<size_t>(k)] = heads[3 * c + static_cast<size_t>(k)];
        }
    }
}

// ------------------------------------------------------------------ 建会话输入
struct SkeletonData {
    std::vector<std::string> names;  // UTF-8
    std::vector<int32_t> parents;    // 根为 -1
    std::vector<uint32_t> flags;     // MIYURA_RIG_BONE_*（长度 0 表示全 0）
    std::vector<double> restMatrices;  // [n x 16]，宿主（UE5）约定：FMatrix 内存布局 = rig 列主序
    std::vector<double> heads, tails;  // [n x 3]，宿主空间（厘米）
    uint32_t Count() const { return static_cast<uint32_t>(names.size()); }
};

struct ColliderDef {
    uint32_t shape = MIYURA_RIG_SHAPE_SPHERE;  // 球或胶囊（其余形状后续）
    std::string boneA, boneB;
    double radius = 5.0;  // 宿主单位（厘米）
    double pointA[3] = {0, 0, 0};
    double pointB[3] = {0, 0, 0};
};

struct ChainRuleOverride {
    std::string rootBone;
    std::string ruleName;
};

// 蒙皮（网格拟合与通用骨架分类共用）：坐标为组件空间（厘米，与骨架同一空间）；CSR 权重
struct SkinData {
    std::vector<double> positions;        // [v x 3]
    std::vector<uint32_t> weightOffsets;  // [v + 1]
    std::vector<uint32_t> weightBones;
    std::vector<float> weights;
    std::vector<uint32_t> meshIds;        // 可空：每顶点所属网格（剔除衣物 / 头发网格对身体拟合的污染）
    uint32_t VertexCount() const { return static_cast<uint32_t>(positions.size() / 3); }
};

// 世界空间定向碰撞体（UE 场景里的盒 / 球 / 胶囊组件挂到骨上）
struct WorldColliderDef {
    std::string bone;
    uint32_t shapeHint = MIYURA_RIG_WORLD_COLLIDER_AUTO;
    uint32_t layerFlags = 0;  // MIYURA_RIG_COLLIDER_LAYER_SECONDARY：二级环境层（家具 / 地形）
    uint32_t group = MIYURA_RIG_GROUP_UNSPECIFIED, ignoreMask = 0;
    double fallbackRadius = 0.0;
    double dimensions[3] = {0, 0, 0};
    double worldMatrix[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    double refBoneWorld[16] = {};  // 全零 = 骨静止矩阵
};

// X4 原语（kind 1–4）：bone 名为空 = 世界绑定端点
struct X4PrimDef {
    uint32_t kind = 1;
    std::string boneA, boneB;
    uint32_t group = MIYURA_RIG_GROUP_UNSPECIFIED, ignoreMask = 0, flags = 0;
    double radiusA = 0.0, radiusB = 0.0;
    double pointA[3] = {0, 0, 0}, pointB[3] = {0, 0, 0};
};

// 实例级扩展参数（miyura_rig_set_extension_param；参数元数据带 PARAM_FLAG_INSTANCE 的字段只能走这里）
struct ExtParamDef {
    uint32_t extensionId = 0;
    std::string name;
    std::vector<float> values;
};

// 按预设自动 X2 连携（默认值照抄 Blender 宿主：闭环、刚度 0.5、最大拉伸比 1.2、迭代 4）
struct AutoX2Def {
    std::string preset;
    uint32_t iterations = 4;
    bool closeLoop = true;
    float stiffness = 0.5f, maxStretchRatio = 1.2f;
};

// [宿主对齐] 逐链覆盖（按链根骨名；与 Blender 宿主的 OV / 高级配置同一组 rig 入口）。全部可选，缺省不调用。
struct CompanionDef {
    uint32_t node = 1;
    std::string root;     // 同伴链根骨名
    uint32_t otherNode = 0;
};
struct OrientTargetDef {
    std::string root;     // 目标链根骨名
    uint32_t node = 0;
    bool terminal = false;
};
struct OrientRefDef {
    uint32_t node = 1;
    OrientTargetDef t[5];  // N / U / D / L / R
};
struct NodeMaskDef {
    uint32_t collider = 0;  // 原语下标（同 get_selection_entries 的 collider）
    uint64_t mask = 0;
};
struct ChainOverrideDef {
    std::string rootBone;
    std::string ruleName;            // 非空：set_chain_group
    std::string presetName;          // 非空：set_chain_preset
    int32_t collisionEnabled = -1;   // -1 不改；0 / 1 = set_chain_collision_enabled
    bool hasFilter = false;          // set_chain_filter
    uint32_t group = 0, ignoreMask = 0;
    std::string targetRoot;          // 非空：显式跨链目标（"-" = 清除）
    std::string referenceBone;       // 非空：X5 参考骨（空 = 自动）
    std::vector<CompanionDef> companions;     // 同伴引用
    std::vector<OrientRefDef> orientRefs;     // 朝向参考
    bool contain = false;                     // 自动内含形状
    uint32_t containFlags = 0;                // MIYURA_RIG_X4_CONTAIN_*
    float containMargin = 0.0f;               // 权威米
    std::vector<NodeMaskDef> nodeMasks;       // 节点排除掩码
};

// [宿主对齐] X2 手动连接（按链根骨名）
struct X2LinkDef {
    std::string rootA, rootB;
    uint32_t firstDepth = 1, pairCount = 1;
    float stiffness = 0.5f, maxStretchRatio = 1.2f;
};

// [宿主对齐] 物理候选来源：只按命名规则（UE 行为，默认）/ rig 候选建议（与 Blender 相同，依赖骨骼标志）
enum class CandidateMode : uint32_t { NamingRules = 0, Suggest = 1 };

// 网格拟合选项（长度为权威米）
struct MeshFitParams {
    bool enabled = false;
    bool taperedLimbs = false;  // MIYURA_RIG_MESHFIT_TAPERED_LIMBS
    float radiusMargin = 0.0f;
};

inline MiyuraRigMeshFitInput MakeMeshFitInput(const SkinData& s) {
    MiyuraRigMeshFitInput mi;
    std::memset(&mi, 0, sizeof mi);
    mi.struct_size = sizeof mi;
    mi.vertex_count = s.VertexCount();
    mi.positions = s.positions.data();
    mi.weight_offsets = s.weightOffsets.data();
    mi.weight_bones = s.weightBones.data();
    mi.weights = s.weights.data();
    mi.mesh_ids = s.meshIds.empty() ? nullptr : s.meshIds.data();
    return mi;
}

inline MiyuraRigSessionConfig DefaultSessionConfig() {
    MiyuraRigSessionConfig c;
    std::memset(&c, 0, sizeof c);
    c.struct_size = sizeof c;
    miyura_rig_session_config_default(&c);
    c.input_space = MIYURA_RIG_INPUT_SPACE_ARMATURE;  // 输入为分量空间矩阵 + 组件到世界矩阵
    return c;
}

struct BuildInput {
    const SkeletonData* skeleton = nullptr;
    std::string rulesJson, presetsJson;
    uint32_t hostPreset = MIYURA_RIG_HOST_PRESET_UE5;
    double referenceOrigin[3] = {0, 0, 0};
    std::vector<std::string> manualAddRoots, manualRemoveRoots;
    std::vector<ChainRuleOverride> ruleOverrides;
    std::vector<ColliderDef> colliders;
    MiyuraRigSessionConfig session = DefaultSessionConfig();
    bool arcLengthSampling = false;
    bool autoExcludePreflight = false;
    // 建模期声明组件（骨架对象）世界矩阵：骨架 / 参考姿态是组件空间（厘米），组件或 Actor 缩放 != 1 时必须声明。
    // 格式与每帧 ArmWorld 完全相同（UE5：列主序 float64，FMatrix 内存布局）。默认不声明（缩放按 1 处理）。
    bool hasArmatureWorld = false;
    double armatureWorld[16] = {};

    // ----（全部可选，缺省 = 行为） ----
    const SkinData* skin = nullptr;   // 非空：链发现前 set_skin（通用骨架分类），网格拟合也用它
    bool hasWorldUp = false;
    float worldUp[3] = {0, 0, 1};     // 组件空间向上轴（UE 一般 +Z）
    MeshFitParams meshFit;
    std::vector<WorldColliderDef> worldColliders;
    std::vector<X4PrimDef> x4Prims;
    std::vector<ExtParamDef> extParams;
    std::vector<AutoX2Def> autoX2;
    std::vector<std::string> autoTargetPresets;  // 对这些预设的链自动设置跨链目标
    uint32_t buildFlags = 0;          // MIYURA_RIG_BUILD_*，与 arcLengthSampling 按位或
    uint32_t selectFlags = 0;         // MIYURA_RIG_SELECT_*
    uint32_t profileVersion = 0;      // 0 / 1 = 档案 1；2 = 档案 2（预设须给 retention_k）
    std::string assetText;            // 非空：走 .miyura 资产模式（跳过分析流程），载入后直接建会话
    uint32_t assetImportFlags = 0;    // MIYURA_RIG_ASSET_IMPORT_*
    bool hasGround = false;           // 会话地面（宿主世界空间，厘米）；开启时构建自动叠加 HINGE_YIELD 与 GROUND_FINAL_CLAMP
    double groundPoint[3] = {0, 0, 0};
    double groundNormal[3] = {0, 0, 1};
    double groundMargin = 1.2;

    // ---- 宿主对齐（全部可选，缺省不调用 = 与上面行为相同） ----
    CandidateMode candidateMode = CandidateMode::NamingRules;
    std::vector<ChainOverrideDef> chainOverrides;
    std::vector<X2LinkDef> x2Links;
    std::vector<std::pair<uint32_t, bool>> extEnabled;  // set_extension_enabled（扩展号, 开关）
    uint32_t deferredWarmup = 0;       // > 0 时建会话后 set_deferred_warmup（仅重置型会话）
    uint32_t chainFrameFlags = 0;      // 非 0 时对全部链 set_chain_frame_flags
    float moveCancelOverride = -1.0f;  // >= 0 时对全部链 set_chain_move_cancel_override
    float nodeForce[3] = {0, 0, 0};    // 非零时全部节点同值 set_node_forces（宿主轴系、厘米 / 帧²）
};

// 取 4x4 列主序矩阵第一列模长（组件均匀缩放的数据搬运级读取；均匀性与剪切校验由 rig 负责）
inline double UniformScaleOf(const double m[16]) {
    return std::sqrt(m[0] * m[0] + m[1] * m[1] + m[2] * m[2]);
}

// 两个缩放值是否相对变化超过阈值（与 rig 帧级一致性判据同为 1e-3）
inline bool ScaleChanged(double declared, double current, double relTol = 1e-3) {
    return std::fabs(current - declared) > relTol * declared;
}

struct BuildReport {
    uint32_t discoveredChains = 0, builtChains = 0, skippedChains = 0;
    uint32_t totalNodes = 0, outputBones = 0, colliders = 0;
    uint32_t preflightOverlaps = 0, hingeViolations = 0;
};

struct FrameParams {
    int64_t frameIndex = 0;
    float dtSeconds = 0.0f;
    float timeScale = 1.0f;
    float wind[3] = {0, 0, 0};  // 宿主轴系
    float blendWeight = 1.0f;
    bool reset = false;
    bool turbulence = false;
    // 移动抵消覆盖 / 暂停 / 跳过
    float moveCancelOverride = 0.0f;  // [0, 1]；1.0 = 全部链完全抵消
    bool pause = false, skip = false;
};

// ------------------------------------------------------------------ 会话宿主：持有 rig 上下文与会话以及全部帧缓冲
class RigRuntime {
public:
    enum class UpdateResult { Hot, NeedsRebuild, Failed };

    RigRuntime() = default;
    RigRuntime(const RigRuntime&) = delete;
    RigRuntime& operator=(const RigRuntime&) = delete;
    ~RigRuntime() { Reset(); }

    void Reset() {
        if (session_) miyura_rig_session_destroy(session_);
        if (ctx_) miyura_rig_destroy(ctx_);
        session_ = nullptr;
        ctx_ = nullptr;
        inMat_.clear();
        outQuat_.clear();
        outBones_.clear();
        nodeForces_.clear();
    }

    bool Valid() const { return session_ != nullptr; }
    MiyuraRigSession* Session() { return session_; }
    MiyuraRigContext* Context() { return ctx_; }
    const MiyuraRigSessionInfo& Info() const { return info_; }
    const std::vector<uint32_t>& OutputBones() const { return outBones_; }
    const BufferPlan& Plan() const { return plan_; }
    double* InMatrices() { return inMat_.data(); }
    double* ArmWorld() { return arm_; }
    const float* OutQuats() const { return outQuat_.data(); }
    const MiyuraRigFrameStats& Stats() const { return stats_; }

    // 建上下文与会话（建模期，允许分配）。失败时保持为空状态。
    RigFailure Build(const BuildInput& in, BuildReport* report = nullptr);

    // 帧循环：调用前由宿主把全部骨骼矩阵填进 InMatrices、组件到世界矩阵填进 ArmWorld。零堆分配。
    RigFailure Step(const FrameParams& p) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        MiyuraRigFrameInfo fi;
        std::memset(&fi, 0, sizeof fi);
        fi.struct_size = sizeof fi;
        fi.flags = MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE;
        if (p.reset) fi.flags |= MIYURA_RIG_FRAME_FLAG_FORCE_RESET;
        if (p.turbulence) fi.flags |= MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE;
        fi.frame_index = p.frameIndex;
        fi.dt_seconds = p.dtSeconds;
        fi.time_scale = p.timeScale;
        fi.global_wind[0] = p.wind[0];
        fi.global_wind[1] = p.wind[1];
        fi.global_wind[2] = p.wind[2];
        fi.blend_weight = p.blendWeight;
        fi.move_cancel_override = p.moveCancelOverride;
        fi.core_frame_flags = (p.pause ? MIYURA_RIG_CORE_FRAME_PAUSE : 0u) | (p.skip ? MIYURA_RIG_CORE_FRAME_SKIP : 0u);
        err_ = NewError();
        const MiyuraRigStatus st = miyura_rig_session_step_online(session_, inMat_.data(), arm_, &fi, outQuat_.data(),
                                                                 nullptr, &stats_, &err_);
        if (st != MIYURA_RIG_OK) return MakeFailure(st, err_);
        return RigFailure();
    }

    // 参数热更新：载入新预设（使分组及其后的阶段作废），按建会话时保存的输入重跑这些阶段，再调用 rig 热更新。
    // 拓扑类改动或 rig 尚不支持时返回 NeedsRebuild（由调用方重建会话）。
    UpdateResult UpdateParams(const std::string& presetsJson, RigFailure* failure = nullptr) {
        if (!session_ || !ctx_) return UpdateResult::NeedsRebuild;
        MiyuraRigError e = NewError();
        MiyuraRigStatus st = miyura_rig_load_presets(ctx_, presetsJson.data(), presetsJson.size(), &e);
        if (st != MIYURA_RIG_OK) {
            if (failure) *failure = MakeFailure(st, e);
            return UpdateResult::Failed;
        }
        // rig 1.x 契约：load_presets 对构建过的上下文按原选项自动重新分组 / 选择 / 预检 / 构建（的整段重跑已不需要）。
        // 自动重新派生失败（返回 WRONG_STATE）时才按保存的输入重跑模型阶段，以便读出具体错误。
        input_.presetsJson = presetsJson;
        e = NewError();
        st = miyura_rig_session_update_params(session_, ctx_, &e);
        if (st == MIYURA_RIG_ERR_WRONG_STATE && input_.assetText.empty()) {
            BuildReport rep;
            RigFailure rf = RunModelStages(input_, &rep);
            if (!rf.Ok()) {
                if (failure) *failure = rf;
                return UpdateResult::Failed;
            }
            e = NewError();
            st = miyura_rig_session_update_params(session_, ctx_, &e);
        }
        if (st == MIYURA_RIG_OK) return UpdateResult::Hot;
        if (failure) *failure = MakeFailure(st, e);
        if (st == MIYURA_RIG_ERR_UNSUPPORTED || e.code == MIYURA_RIG_CODE_TOPOLOGY_MISMATCH || e.code == MIYURA_RIG_CODE_UNSUPPORTED)
            return UpdateResult::NeedsRebuild;
        return UpdateResult::Failed;
    }

    // ---- 会话级输入（建模期或帧间调用；失败不改状态） ----
    RigFailure SetGround(bool enabled, const double point[3], const double normal[3], double margin) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        MiyuraRigGround g;
        std::memset(&g, 0, sizeof g);
        g.struct_size = sizeof g;
        g.flags = enabled ? MIYURA_RIG_GROUND_FLAG_ENABLED : 0u;
        for (int k = 0; k < 3; ++k) {
            g.point[k] = point ? point[k] : 0.0;
            g.normal[k] = normal ? normal[k] : 0.0;
        }
        g.margin = margin;
        err_ = NewError();
        return Call(miyura_rig_session_set_ground(session_, enabled ? &g : nullptr, &err_));
    }
    // 宿主世界空间（厘米）；chainRanges 为空 = 每条链测全部
    RigFailure SetDynamicColliders(const std::vector<MiyuraRigDynamicCollider>& c, const std::vector<uint32_t>& chainRanges = {},
                                   bool oneShot = false) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        err_ = NewError();
        return Call(miyura_rig_session_set_dynamic_colliders(session_, c.empty() ? nullptr : c.data(), static_cast<uint32_t>(c.size()),
                                                             chainRanges.empty() ? nullptr : chainRanges.data(),
                                                             oneShot ? MIYURA_RIG_SESSION_INPUT_ONE_SHOT : 0u, &err_));
    }
    // [total_node_count x 3]（宿主轴系、厘米 / 帧²）；nullptr 清除
    RigFailure SetNodeForces(const float* forces, bool oneShot = false) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        err_ = NewError();
        return Call(miyura_rig_session_set_node_forces(session_, forces, oneShot ? MIYURA_RIG_SESSION_INPUT_ONE_SHOT : 0u, &err_));
    }
    // chain = 核心链序，-1 = 全部链；flags = MIYURA_RIG_CHAIN_FRAME_*
    RigFailure SetChainFrameFlags(int32_t chain, uint32_t flags) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        err_ = NewError();
        return Call(miyura_rig_session_set_chain_frame_flags(session_, chain, flags, &err_));
    }
    // value 在 [0, 1] 覆盖该链；< 0 清除
    RigFailure SetChainMoveCancelOverride(int32_t chain, float value) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        err_ = NewError();
        return Call(miyura_rig_session_set_chain_move_cancel_override(session_, chain, value, &err_));
    }
    // 立即预热（用当前 InMatrices / ArmWorld）或推迟到下一步；仅 DISCONTINUITY_RESET 策略会话
    RigFailure Warmup(uint32_t rounds, const float wind[3] = nullptr) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        err_ = NewError();
        return Call(miyura_rig_session_warmup(session_, inMat_.data(), arm_, wind, rounds, &err_));
    }
    RigFailure SetDeferredWarmup(uint32_t rounds) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        err_ = NewError();
        return Call(miyura_rig_session_set_deferred_warmup(session_, rounds, &err_));
    }
    // X10：每帧抓取目标（下一步生效）；count = 0 清除
    RigFailure SetGrabTargets(const std::vector<MiyuraRigGrabTarget>& t) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        err_ = NewError();
        return Call(miyura_rig_session_set_grab_targets(session_, t.empty() ? nullptr : t.data(), static_cast<uint32_t>(t.size()), &err_));
    }

    // 离线烘焙（Editor 侧）：allMatrices [F x inMatrixDoubles]，allArm [F x 16]；输出 [F x OutputBones x 4]
    RigFailure BakeOffline(const std::vector<double>& allMatrices, const std::vector<double>& allArm,
                           const std::vector<FrameParams>& frames, std::vector<float>& outQuats) {
        if (!session_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "session not built");
        const size_t F = frames.size();
        if (allMatrices.size() != F * plan_.inMatrixDoubles || allArm.size() != F * 16)
            return MakeFailure(MIYURA_RIG_ERR_INVALID_ARGUMENT, "bake input size mismatch");
        std::vector<MiyuraRigFrameInfo> fis(F);
        for (size_t i = 0; i < F; ++i) fis[i] = MakeFrameInfo(frames[i]);
        outQuats.assign(F * plan_.outQuatFloats, 0.0f);
        err_ = NewError();
        return Call(miyura_rig_session_bake_offline(session_, allMatrices.data(), allArm.data(), fis.data(), static_cast<uint32_t>(F),
                                                    outQuats.data(), nullptr, nullptr, &err_));
    }

    // .miyura 资产导出（已构建模型；分析模式或资产模式）
    RigFailure ExportAsset(std::string& out, uint32_t flags = 0) const {
        out.clear();
        if (!ctx_) return MakeFailure(MIYURA_RIG_ERR_WRONG_STATE, "context not built");
        MiyuraRigAssetExportOptions o{static_cast<uint32_t>(sizeof(MiyuraRigAssetExportOptions)), flags};
        MiyuraRigError e = NewError();
        size_t len = 0;
        // 探测：实现按通用文本输出约定返回 BUFFER_TOO_SMALL 并写 *out_len；正式调用须多留结尾 0 的 1 字节
        MiyuraRigStatus st = miyura_rig_export_asset(ctx_, &o, nullptr, 0, &len, &e);
        if (st != MIYURA_RIG_OK && st != MIYURA_RIG_ERR_BUFFER_TOO_SMALL) return MakeFailure(st, e);
        out.assign(len + 1, '\0');
        e = NewError();
        st = miyura_rig_export_asset(ctx_, &o, &out[0], out.size(), &len, &e);
        if (st != MIYURA_RIG_OK) {
            out.clear();
            return MakeFailure(st, e);
        }
        out.resize(len);
        return RigFailure();
    }
    MiyuraRigAssetInfo AssetInfo() const {
        MiyuraRigAssetInfo ai;
        std::memset(&ai, 0, sizeof ai);
        ai.struct_size = sizeof ai;
        if (ctx_) miyura_rig_get_asset_info(ctx_, &ai);
        return ai;
    }
    // 按发现序的人形自动参考骨（骨架下标，-1 无）。构建时 x5.blend_weight > 0 且未手动指定的链自动采用
    std::vector<int32_t> SuggestReferenceBones() const {
        std::vector<int32_t> r;
        size_t need = 0;
        if (!ctx_ || miyura_rig_suggest_chain_reference_bones(ctx_, nullptr, 0, &need) == MIYURA_RIG_ERR_NULL_POINTER) return r;
        r.assign(need, -1);
        if (need && miyura_rig_suggest_chain_reference_bones(ctx_, r.data(), r.size(), &need) != MIYURA_RIG_OK) r.clear();
        return r;
    }

    // ---- 宿主对齐：只读诊断与建议（与 Blender diag.details / 建议按钮同口径） ----
    std::vector<std::string> Diagnostics(size_t k = 20) const;
    // X2 建议（Blender「X2 建议」同参数：闭环、刚度 0.5、最大拉伸比 1.2），按链根骨名
    std::vector<X2LinkDef> SuggestX2Links() const;
    // 参考骨建议：(链根骨名, 参考骨名)，只列有建议的链
    std::vector<std::pair<std::string, std::string>> SuggestReferenceBoneNames() const;

    static MiyuraRigFrameInfo MakeFrameInfo(const FrameParams& p) {
        MiyuraRigFrameInfo fi;
        std::memset(&fi, 0, sizeof fi);
        fi.struct_size = sizeof fi;
        fi.flags = MIYURA_RIG_FRAME_FLAG_USE_TIME_SCALE;
        if (p.reset) fi.flags |= MIYURA_RIG_FRAME_FLAG_FORCE_RESET;
        if (p.turbulence) fi.flags |= MIYURA_RIG_FRAME_FLAG_ENABLE_WIND_TURBULENCE;
        fi.frame_index = p.frameIndex;
        fi.dt_seconds = p.dtSeconds;
        fi.time_scale = p.timeScale;
        for (int k = 0; k < 3; ++k) fi.global_wind[k] = p.wind[k];
        fi.blend_weight = p.blendWeight;
        fi.move_cancel_override = p.moveCancelOverride;
        fi.core_frame_flags = (p.pause ? MIYURA_RIG_CORE_FRAME_PAUSE : 0u) | (p.skip ? MIYURA_RIG_CORE_FRAME_SKIP : 0u);
        return fi;
    }

private:
    RigFailure Call(MiyuraRigStatus st) { return st == MIYURA_RIG_OK ? RigFailure() : MakeFailure(st, err_); }

    MiyuraRigContext* ctx_ = nullptr;
    MiyuraRigSession* session_ = nullptr;
    MiyuraRigSessionInfo info_{};
    BufferPlan plan_{};
    std::vector<uint32_t> outBones_;
    std::vector<double> inMat_;
    double arm_[16] = {1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1, 0, 0, 0, 0, 1};
    std::vector<float> outQuat_;
    std::vector<float> nodeForces_;  // 逐节点外力（会话存续期间保持有效）
    MiyuraRigFrameStats stats_{static_cast<uint32_t>(sizeof(MiyuraRigFrameStats))};
    MiyuraRigError err_{};
    BuildInput input_;  // 建会话时的输入副本（skeleton 指针须在会话存续期间保持有效）

    RigFailure RunModelStages(const BuildInput& in, BuildReport* report);
    RigFailure CreateSession(const BuildInput& in, const SkeletonData& sk);
    std::string ChainRootName(uint32_t chain) const;
};

// 两段式查询（rig 通用约定：先传 NULL 取 needed，再取数据）
template <class T, class F>
inline std::vector<T> QueryList(F f) {
    size_t need = 0;
    f(static_cast<T*>(nullptr), static_cast<size_t>(0), &need);
    std::vector<T> v(need);
    if (need && f(v.data(), v.size(), &need) != MIYURA_RIG_OK) v.clear();
    if (need < v.size()) v.resize(need);
    return v;
}

// [宿主对齐] 预设参数编辑（与 Blender「应用修改」同一条路：set_preset_param 逐项写入，再 export_presets）。
// presetName 为空 = 全部预设。实例级扩展字段会被 rig 以 215 拒收（应走 BuildInput.extParams）。
struct PresetParamEdit {
    std::string presetName;
    std::string name;  // rig 参数名（如 stiffness、hinge_min[0]、x5.blend_weight）
    std::vector<float> values;
};
inline RigFailure ApplyPresetParams(const std::string& presetsJson, const std::vector<PresetParamEdit>& edits, std::string& out) {
    out.clear();
    MiyuraRigContext* c = nullptr;
    if (miyura_rig_create(&c) != MIYURA_RIG_OK) return MakeFailure(MIYURA_RIG_ERR_OUT_OF_MEMORY, "miyura_rig_create failed");
    struct Guard {
        MiyuraRigContext* c;
        ~Guard() { miyura_rig_destroy(c); }
    } guard{c};
    MiyuraRigError e = NewError();
    MiyuraRigStatus st = miyura_rig_load_presets(c, presetsJson.data(), presetsJson.size(), &e);
    if (st != MIYURA_RIG_OK) return MakeFailure(st, e);
    MiyuraRigCounts cnt;
    std::memset(&cnt, 0, sizeof cnt);
    cnt.struct_size = sizeof cnt;
    miyura_rig_query_counts(c, &cnt);
    std::vector<std::string> names(cnt.preset_count);
    for (uint32_t i = 0; i < cnt.preset_count; ++i) {
        size_t need = 0;
        miyura_rig_get_preset_text(c, i, MIYURA_RIG_PRESET_TEXT_NAME, nullptr, 0, &need);
        names[i].assign(need + 1, '\0');
        if (miyura_rig_get_preset_text(c, i, MIYURA_RIG_PRESET_TEXT_NAME, &names[i][0], names[i].size(), &need) == MIYURA_RIG_OK)
            names[i].resize(need);
    }
    // 两遍：第一遍忽略失败（字段间约束如 hinge_min <= hinge_max 与写入顺序有关），第二遍报第一个错误（同 Blender _apply）
    for (int pass = 0; pass < 2; ++pass)
        for (const PresetParamEdit& ed : edits)
            for (uint32_t i = 0; i < cnt.preset_count; ++i) {
                if (!ed.presetName.empty() && names[i] != ed.presetName) continue;
                e = NewError();
                st = miyura_rig_set_preset_param(c, i, ed.name.data(), ed.name.size(), ed.values.data(),
                                                 static_cast<uint32_t>(ed.values.size()), &e);
                if (st != MIYURA_RIG_OK && pass == 1) {
                    RigFailure f = MakeFailure(st, e);
                    if (f.path.empty()) f.path = ed.name;
                    return f;
                }
            }
    size_t need = 0;
    miyura_rig_export_presets(c, nullptr, 0, &need);
    out.assign(need + 1, '\0');
    if ((st = miyura_rig_export_presets(c, &out[0], out.size(), &need)) != MIYURA_RIG_OK) {
        out.clear();
        return MakeFailure(st, "export_presets failed");
    }
    out.resize(need);
    return RigFailure();
}

inline std::string RigRuntime::ChainRootName(uint32_t chain) const {
    MiyuraRigChainInfo ci;
    std::memset(&ci, 0, sizeof ci);
    ci.struct_size = sizeof ci;
    const SkeletonData* sk = input_.skeleton;
    if (!ctx_ || !sk || miyura_rig_get_chain_info(ctx_, chain, &ci) != MIYURA_RIG_OK || ci.root_bone < 0 ||
        static_cast<uint32_t>(ci.root_bone) >= sk->Count())
        return std::string();
    return sk->names[static_cast<size_t>(ci.root_bone)];
}

inline std::vector<X2LinkDef> RigRuntime::SuggestX2Links() const {
    std::vector<X2LinkDef> out;
    if (!ctx_) return out;
    MiyuraRigX2SuggestOptions o{static_cast<uint32_t>(sizeof(MiyuraRigX2SuggestOptions)), MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP, 0.5f, 1.2f};
    for (const MiyuraRigX2Link& x : QueryList<MiyuraRigX2Link>([&](MiyuraRigX2Link* b, size_t cap, size_t* nd) {
             return miyura_rig_suggest_x2_links(ctx_, &o, b, cap, nd);
         }))
        out.push_back(X2LinkDef{ChainRootName(x.chain_a), ChainRootName(x.chain_b), x.first_depth, x.pair_count, x.stiffness,
                                x.max_stretch_ratio});
    return out;
}

inline std::vector<std::pair<std::string, std::string>> RigRuntime::SuggestReferenceBoneNames() const {
    std::vector<std::pair<std::string, std::string>> out;
    const std::vector<int32_t> r = SuggestReferenceBones();
    const SkeletonData* sk = input_.skeleton;
    for (size_t c = 0; sk && c < r.size(); ++c)
        if (r[c] >= 0 && static_cast<uint32_t>(r[c]) < sk->Count())
            out.emplace_back(ChainRootName(static_cast<uint32_t>(c)), sk->names[static_cast<size_t>(r[c])]);
    return out;
}

inline std::vector<std::string> RigRuntime::Diagnostics(size_t k) const {
    std::vector<std::string> L;
    if (!ctx_) return L;
    char b[512];
    const SkeletonData* sk = input_.skeleton;
    auto bone = [&](int64_t i) { return sk && i >= 0 && static_cast<uint64_t>(i) < sk->Count() ? sk->names[static_cast<size_t>(i)] : std::string("-"); };
    MiyuraRigModelCounts mc;
    std::memset(&mc, 0, sizeof mc);
    mc.struct_size = sizeof mc;
    miyura_rig_query_model_counts(ctx_, &mc);
    const auto hv = QueryList<MiyuraRigHingeViolation>([&](MiyuraRigHingeViolation* p, size_t c, size_t* n) { return miyura_rig_get_hinge_violations(ctx_, p, c, n); });
    const auto pf = QueryList<MiyuraRigPreflightEntry>([&](MiyuraRigPreflightEntry* p, size_t c, size_t* n) { return miyura_rig_get_preflight_entries(ctx_, p, c, n); });
    const auto c3 = QueryList<MiyuraRigC3ScreenEntry>([&](MiyuraRigC3ScreenEntry* p, size_t c, size_t* n) { return miyura_rig_get_c3_screen(ctx_, p, c, n); });
    const auto mf = QueryList<MiyuraRigMeshFitEntry>([&](MiyuraRigMeshFitEntry* p, size_t c, size_t* n) { return miyura_rig_get_mesh_fit_entries(ctx_, p, c, n); });
    size_t selTotal = 0;
    for (uint32_t c = 0; c < mc.chain_count; ++c) {
        size_t need = 0;
        miyura_rig_get_selection_entries(ctx_, c, nullptr, 0, &need);
        selTotal += need;
    }
    std::snprintf(b, sizeof b, "chains=%u built=%u colliders=%u hinge_violations=%zu preflight_entries=%zu c3_screen=%zu mesh_fit_entries=%zu selection_entries=%zu",
                  mc.chain_count, mc.built_chain_count, mc.collider_count, hv.size(), pf.size(), c3.size(), mf.size(), selTotal);
    L.push_back(b);
    std::snprintf(b, sizeof b, "x9_skipped=%u c3_clamped=%u c3_near=%u", mc.x9_skipped_pair_limit, mc.c3_clamped_node_count, mc.c3_near_neutral_count);
    L.push_back(b);
    auto more = [&](const char* tag, size_t total) {
        if (total > k) {
            std::snprintf(b, sizeof b, "[%s] +%zu", tag, total - k);
            L.push_back(b);
        }
    };
    for (size_t i = 0; i < hv.size() && i < k; ++i) {
        std::snprintf(b, sizeof b, "[hinge] ch%u n%u ax%u rest=%.3f [%.3f,%.3f]", hv[i].chain, hv[i].node, hv[i].axis, hv[i].rest_angle, hv[i].limit_min, hv[i].limit_max);
        L.push_back(b);
    }
    more("hinge", hv.size());
    for (size_t i = 0; i < pf.size() && i < k; ++i) {
        std::snprintf(b, sizeof b, "[preflight] ch%u n%u col%u %.1fmm", pf[i].chain, pf[i].node, pf[i].collider, pf[i].depth * 1e3);
        L.push_back(b);
    }
    more("preflight", pf.size());
    for (size_t i = 0; i < c3.size() && i < k; ++i) {
        std::snprintf(b, sizeof b, "[c3] ch%u n%u flags=0x%x", c3[i].chain, c3[i].node, c3[i].flags);
        L.push_back(b);
    }
    more("c3", c3.size());
    for (size_t i = 0; i < mf.size() && i < k; ++i) {
        std::snprintf(b, sizeof b, "[meshfit] %s st%u v%u r=%.1fmm", bone(mf[i].bone).c_str(), mf[i].status, mf[i].vertex_count, mf[i].radius * 1e3);
        L.push_back(b);
    }
    more("meshfit", mf.size());
    const auto sg = SuggestReferenceBones();
    const auto rb = QueryList<int32_t>([&](int32_t* p, size_t c, size_t* n) { return miyura_rig_get_chain_reference_bones(ctx_, p, c, n); });
    for (uint32_t c = 0; c < mc.chain_count && c < 2 * k; ++c) {
        MiyuraRigChainInfo ci;
        std::memset(&ci, 0, sizeof ci);
        ci.struct_size = sizeof ci;
        miyura_rig_get_chain_info(ctx_, c, &ci);
        MiyuraRigChainTargetInfo t;
        std::memset(&t, 0, sizeof t);
        t.struct_size = sizeof t;
        miyura_rig_get_chain_target(ctx_, c, &t, nullptr);
        size_t nx = 0, ns = 0;
        miyura_rig_get_x4_selection(ctx_, c, nullptr, 0, &nx);
        miyura_rig_get_selection_entries(ctx_, c, nullptr, 0, &ns);
        std::snprintf(b, sizeof b, "[chain%u] %s nodes=%u target=%d->%d%s x4=%zu sel=%zu ref=%s/%s", c, bone(ci.root_bone).c_str(), ci.node_count,
                      t.target_chain, t.built_target, t.gated ? " gated" : "", nx, ns, bone(c < rb.size() ? rb[c] : -1).c_str(),
                      bone(c < sg.size() ? sg[c] : -1).c_str());
        L.push_back(b);
    }
    for (const ChainOverrideDef& o : input_.chainOverrides) {
        int32_t ch = -1;
        for (uint32_t c = 0; c < mc.chain_count && ch < 0; ++c)
            if (ChainRootName(c) == o.rootBone) ch = static_cast<int32_t>(c);
        if (ch < 0) continue;
        for (const NodeMaskDef& m : o.nodeMasks) {
            uint64_t v = 0;
            miyura_rig_get_collider_node_mask(ctx_, static_cast<uint32_t>(ch), m.collider, &v);
            std::snprintf(b, sizeof b, "[nmask] %s col%u=0x%llx", o.rootBone.c_str(), m.collider, static_cast<unsigned long long>(v));
            L.push_back(b);
        }
        for (const CompanionDef& cd : o.companions) {
            const auto q = QueryList<MiyuraRigCompanionRef>([&](MiyuraRigCompanionRef* p, size_t c, size_t* n) {
                return miyura_rig_get_chain_companions(ctx_, static_cast<uint32_t>(ch), cd.node, p, c, n);
            });
            std::string s = "[comp] " + o.rootBone + ":" + std::to_string(cd.node);
            for (const MiyuraRigCompanionRef& r : q) s += " (" + std::to_string(r.chain) + "," + std::to_string(r.node) + ")";
            L.push_back(s);
        }
        for (const OrientRefDef& od : o.orientRefs) {
            MiyuraRigOrientRef r;
            std::memset(&r, 0, sizeof r);
            r.struct_size = sizeof r;
            uint32_t set = 0;
            miyura_rig_get_node_orient_ref(ctx_, static_cast<uint32_t>(ch), od.node, &r, &set);
            std::snprintf(b, sizeof b, "[orient] %s:%u set=%u N=(%u,%u) U=(%u,%u) D=(%u,%u) L=(%u,%u) R=(%u,%u)", o.rootBone.c_str(), od.node, set,
                          r.n.chain, r.n.node, r.u.chain, r.u.node, r.d.chain, r.d.node, r.l.chain, r.l.node, r.r.chain, r.r.node);
            L.push_back(b);
        }
    }
    {
        const auto x2 = QueryList<MiyuraRigX2Link>([&](MiyuraRigX2Link* p, size_t c, size_t* n) { return miyura_rig_get_x2_links(ctx_, p, c, n); });
        const auto rd = QueryList<float>([&](float* p, size_t c, size_t* n) { return miyura_rig_get_x2_rest_distances(ctx_, p, c, n); });
        std::string s = "[x2]";
        for (const MiyuraRigX2Link& x : x2) {
            std::snprintf(b, sizeof b, " (%u,%u,%u,%u,%.3f,%.3f)", x.chain_a, x.chain_b, x.first_depth, x.pair_count, x.stiffness, x.max_stretch_ratio);
            s += b;
        }
        L.push_back(s + " rest=" + std::to_string(rd.size()));
    }
    {
        std::unordered_map<uint32_t, uint32_t> src;
        for (uint32_t i = 0; i < mc.collider_count; ++i) {
            uint32_t u = 0;
            miyura_rig_get_collider_source(ctx_, i, &u);
            ++src[u];
        }
        std::string s = "[ext] model=";
        for (uint32_t x : QueryList<uint32_t>([&](uint32_t* p, size_t c, size_t* n) { return miyura_rig_get_model_extensions(ctx_, p, c, n); }))
            s += std::to_string(x) + " ";
        s += "sources=";
        for (const auto& kv : src) s += std::to_string(kv.first) + ":" + std::to_string(kv.second) + " ";
        L.push_back(s);
        for (const ParamMeta& m : LoadParamMeta()) {
            if (!(m.info.flags & MIYURA_RIG_PARAM_FLAG_INSTANCE) || m.name.size() < 3 || m.name[0] != 'x') continue;
            const size_t dot = m.name.find('.');
            if (dot == std::string::npos) continue;
            float v[16];
            uint32_t cnt = 0;
            const std::string f = m.name.substr(dot + 1);
            if (miyura_rig_get_extension_param(ctx_, static_cast<uint32_t>(std::atoi(m.name.c_str() + 1)), f.data(), f.size(), v, 16, &cnt) != MIYURA_RIG_OK)
                continue;
            std::string t = "[ext] " + m.name + "=";
            for (uint32_t i = 0; i < cnt; ++i) {
                std::snprintf(b, sizeof b, "%s%g", i ? "," : "", v[i]);
                t += b;
            }
            L.push_back(t);
        }
    }
    if (session_) {
        MiyuraRigGround g;
        std::memset(&g, 0, sizeof g);
        g.struct_size = sizeof g;
        uint32_t dw = 0, ff = 0;
        miyura_rig_session_get_ground(session_, &g, nullptr);
        miyura_rig_session_get_deferred_warmup(session_, &dw, nullptr);
        std::string s;
        for (uint32_t x : QueryList<uint32_t>([&](uint32_t* p, size_t c, size_t* n) { return miyura_rig_session_get_extensions(session_, p, c, n); }))
            s += std::to_string(x) + " ";
        std::snprintf(b, sizeof b, "[session] ground=%u z=%.4f m=%.4f deferred_warmup=%u ext=%s", g.flags, g.point[2], g.margin, dw, s.c_str());
        L.push_back(b);
        if (mc.chain_count && miyura_rig_session_get_chain_frame_flags(session_, 0, &ff, nullptr) == MIYURA_RIG_OK) {
            std::snprintf(b, sizeof b, "[session] chain0_frame_flags=%u", ff);
            L.push_back(b);
        }
        uint32_t cs[52] = {};
        if (miyura_rig_session_read_core_frame_stats(session_, -1, cs, sizeof cs, nullptr) == MIYURA_RIG_OK) {
            std::snprintf(b, sizeof b, "[core] steps=%u hits=%u,%u,%u,%u,%u,%u,%u,%u,%u residual_mask=0x%x conflicts=%u", cs[3], cs[8], cs[9], cs[10],
                          cs[11], cs[12], cs[13], cs[14], cs[15], cs[16], cs[18], cs[19]);
            L.push_back(b);
        }
    }
    return L;
}

inline RigFailure RigRuntime::Build(const BuildInput& in, BuildReport* report) {
    Reset();
    if (!in.skeleton || in.skeleton->Count() == 0) return MakeFailure(MIYURA_RIG_ERR_INVALID_ARGUMENT, "empty skeleton");
    const SkeletonData& sk = *in.skeleton;
    const uint32_t n = sk.Count();
    if (sk.parents.size() != n || sk.restMatrices.size() != static_cast<size_t>(n) * 16 || sk.heads.size() != static_cast<size_t>(n) * 3 ||
        sk.tails.size() != static_cast<size_t>(n) * 3 || (!sk.flags.empty() && sk.flags.size() != n))
        return MakeFailure(MIYURA_RIG_ERR_INVALID_ARGUMENT, "skeleton array size mismatch");

    MiyuraRigError e = NewError();
    MiyuraRigStatus st = miyura_rig_create(&ctx_);
    if (st != MIYURA_RIG_OK) {
        ctx_ = nullptr;
        return MakeFailure(st, "miyura_rig_create failed");
    }
    auto fail = [&](MiyuraRigStatus s) {
        RigFailure f = MakeFailure(s, e);
        Reset();
        return f;
    };

    MiyuraRigHostConvention hc;
    std::memset(&hc, 0, sizeof hc);
    hc.struct_size = sizeof hc;
    if ((st = miyura_rig_get_host_preset(in.hostPreset, &hc)) != MIYURA_RIG_OK) return fail(st);
    for (int k = 0; k < 3; ++k) hc.reference_origin[k] = in.referenceOrigin[k];
    if ((st = miyura_rig_set_host_convention(ctx_, &hc, &e)) != MIYURA_RIG_OK) return fail(st);
    if (in.hasArmatureWorld &&
        (st = miyura_rig_set_armature_world(ctx_, in.armatureWorld, MIYURA_RIG_ARMATURE_WORLD_NO_WORLD_UP, &e)) != MIYURA_RIG_OK)
        return fail(st);  // 417（非均匀缩放 / 剪切）、402 等原样带出
    // [宿主对齐] 资产模式照 Blender 宿主（assets.load）：不载入规则 / 预设（资产自带）、不设扩展参数、
    // 不声明世界向上轴、不设蒙皮，骨骼标志全 0；分析模式顺序同 Blender build_pipeline。
    const bool assetMode = !in.assetText.empty();
    if (!assetMode) {
        if ((st = miyura_rig_load_rules(ctx_, in.rulesJson.data(), in.rulesJson.size(), &e)) != MIYURA_RIG_OK) return fail(st);
        if ((st = miyura_rig_load_presets(ctx_, in.presetsJson.data(), in.presetsJson.size(), &e)) != MIYURA_RIG_OK) return fail(st);
        // 实例级扩展参数与扩展启停：载入预设之后、载入骨架之前（同 Blender）
        for (const ExtParamDef& x : in.extParams)
            if ((st = miyura_rig_set_extension_param(ctx_, x.extensionId, x.name.data(), x.name.size(),
                                                     x.values.empty() ? nullptr : x.values.data(),
                                                     static_cast<uint32_t>(x.values.size()), &e)) != MIYURA_RIG_OK)
                return fail(st);
        for (const auto& x : in.extEnabled)
            if ((st = miyura_rig_set_extension_enabled(ctx_, x.first, x.second ? 1u : 0u, &e)) != MIYURA_RIG_OK) return fail(st);
    }

    std::vector<MiyuraRigBoneEntry> entries(n);
    std::unordered_map<std::string, uint32_t> byName;
    byName.reserve(n);
    for (uint32_t i = 0; i < n; ++i) {
        entries[i].name = sk.names[i].data();
        entries[i].name_len = sk.names[i].size();
        entries[i].parent = sk.parents[i];
        entries[i].flags = (assetMode || sk.flags.empty()) ? 0u : sk.flags[i];
        byName.emplace(sk.names[i], i);
    }
    MiyuraRigSkeletonDesc sd;
    std::memset(&sd, 0, sizeof sd);
    sd.struct_size = sizeof sd;
    sd.bone_count = n;
    sd.bones = entries.data();
    sd.rest_matrices = sk.restMatrices.data();
    sd.head_positions = sk.heads.data();
    sd.tail_positions = sk.tails.data();
    if ((st = miyura_rig_load_skeleton(ctx_, &sd, &e)) != MIYURA_RIG_OK) return fail(st);

    if (assetMode) {  // .miyura 资产模式：模型原样来自资产，不跑分析流程
        MiyuraRigAssetImportOptions io;
        std::memset(&io, 0, sizeof io);
        io.struct_size = sizeof io;
        miyura_rig_asset_import_options_default(&io);
        io.flags = in.assetImportFlags;
        if ((st = miyura_rig_load_asset(ctx_, in.assetText.data(), in.assetText.size(), &io, &e)) != MIYURA_RIG_OK) return fail(st);
        if (report) {
            MiyuraRigModelCounts mc;
            std::memset(&mc, 0, sizeof mc);
            mc.struct_size = sizeof mc;
            miyura_rig_query_model_counts(ctx_, &mc);
            report->discoveredChains = mc.chain_count;
            report->builtChains = mc.built_chain_count;
            report->totalNodes = mc.total_nodes;
            report->outputBones = mc.output_bone_count;
        }
        return CreateSession(in, sk);
    }
    if (in.hasWorldUp && (st = miyura_rig_set_world_up(ctx_, in.worldUp, &e)) != MIYURA_RIG_OK) return fail(st);
    // 蒙皮只在会跑网格拟合时设置（Blender 口径：拟合开、且没有世界碰撞体）
    if (in.skin && in.meshFit.enabled && in.worldColliders.empty()) {
        if (in.skin->weightOffsets.size() != static_cast<size_t>(in.skin->VertexCount()) + 1u ||
            in.skin->positions.size() % 3u != 0u)
            return fail(MIYURA_RIG_ERR_INVALID_ARGUMENT);
        const MiyuraRigMeshFitInput mi = MakeMeshFitInput(*in.skin);
        if ((st = miyura_rig_set_skin(ctx_, &mi, &e)) != MIYURA_RIG_OK) return fail(st);
    }

    // 物理候选。NamingRules（默认）：只采用命中命名规则（且不命中非物理骨模式）的骨骼，其余靠手动加入；
    // Suggest：与 Blender 相同取 rig 的候选建议（依赖骨骼的动画 / 末端标志，宿主须按实际填写）。
    std::vector<MiyuraRigCandidate> cands;
    if (in.candidateMode == CandidateMode::Suggest) {
        if ((st = miyura_rig_suggest_candidates(ctx_)) != MIYURA_RIG_OK) return fail(st);
        for (uint32_t i = 0; i < n; ++i) {
            MiyuraRigSuggestion sg;
            std::memset(&sg, 0, sizeof sg);
            sg.struct_size = sizeof sg;
            if (miyura_rig_get_suggestion(ctx_, i, &sg) != MIYURA_RIG_OK || !sg.suggested) continue;
            MiyuraRigCandidate c;
            std::memset(&c, 0, sizeof c);
            c.bone = i;
            c.group = MIYURA_RIG_GROUP_UNSPECIFIED;
            cands.push_back(c);
        }
    } else {
        for (uint32_t i = 0; i < n; ++i) {
            MiyuraRigClassifyResult cr;
            std::memset(&cr, 0, sizeof cr);
            cr.struct_size = sizeof cr;
            if (miyura_rig_classify_name(ctx_, sk.names[i].data(), sk.names[i].size(), &cr) != MIYURA_RIG_OK) continue;
            if (!sk.flags.empty() && (sk.flags[i] & MIYURA_RIG_BONE_IS_END)) continue;  // 末端 / 零长度骨不作候选
            if (cr.matched && !cr.non_physical) {
                MiyuraRigCandidate c;
                std::memset(&c, 0, sizeof c);
                c.bone = i;
                c.group = MIYURA_RIG_GROUP_UNSPECIFIED;
                cands.push_back(c);
            }
        }
    }
    if ((st = miyura_rig_set_candidates(ctx_, cands.empty() ? nullptr : cands.data(), static_cast<uint32_t>(cands.size()), &e)) !=
        MIYURA_RIG_OK)
        return fail(st);
    for (const std::string& nm : in.manualAddRoots) {
        auto it = byName.find(nm);
        if (it != byName.end()) miyura_rig_manual_add_chain_root(ctx_, it->second);
    }
    for (const std::string& nm : in.manualRemoveRoots) {
        auto it = byName.find(nm);
        if (it != byName.end()) miyura_rig_manual_remove_chain_root(ctx_, it->second);
    }
    if ((st = miyura_rig_discover_chains(ctx_, &e)) != MIYURA_RIG_OK) return fail(st);
    {
        RigFailure sf = RunModelStages(in, report);
        if (!sf.Ok()) {
            Reset();
            return sf;
        }
    }
    return CreateSession(in, sk);
}

inline RigFailure RigRuntime::CreateSession(const BuildInput& in, const SkeletonData& sk) {
    input_ = in;
    MiyuraRigError e = NewError();
    MiyuraRigStatus st;
    if ((st = miyura_rig_session_create(ctx_, &in.session, &session_, &e)) != MIYURA_RIG_OK) {
        session_ = nullptr;
        RigFailure f = MakeFailure(st, e);
        Reset();
        return f;
    }
    info_ = MiyuraRigSessionInfo{};
    info_.struct_size = sizeof info_;
    miyura_rig_session_query_info(session_, &info_);
    plan_ = BufferPlan::From(info_);
    size_t need = 0;
    miyura_rig_session_get_output_bones(session_, nullptr, 0, &need);
    outBones_.assign(need, 0u);
    if (need) miyura_rig_session_get_output_bones(session_, outBones_.data(), outBones_.size(), &need);
    // 预分配全部帧缓冲；输入矩阵先填静止姿态，帧循环里宿主只覆盖当前需要求值的骨骼
    inMat_ = sk.restMatrices;
    inMat_.resize(plan_.inMatrixDoubles, 0.0);
    outQuat_.assign(plan_.outQuatFloats, 0.0f);
    // 会话级输入，顺序同 Blender open_session：地面 -> 延迟预热 -> 逐链帧标志 -> move_cancel 覆盖 -> 逐节点外力
    RigFailure sf;
    if (in.hasGround) sf = SetGround(true, in.groundPoint, in.groundNormal, in.groundMargin);  // 地面
    if (sf.Ok() && in.deferredWarmup > 0) sf = SetDeferredWarmup(in.deferredWarmup);
    if (sf.Ok() && in.chainFrameFlags) sf = SetChainFrameFlags(-1, in.chainFrameFlags);
    if (sf.Ok() && in.moveCancelOverride >= 0.0f) sf = SetChainMoveCancelOverride(-1, in.moveCancelOverride);
    if (sf.Ok() && (in.nodeForce[0] != 0.0f || in.nodeForce[1] != 0.0f || in.nodeForce[2] != 0.0f)) {
        nodeForces_.resize(static_cast<size_t>(info_.total_node_count) * 3u);
        for (size_t i = 0; i < nodeForces_.size(); ++i) nodeForces_[i] = in.nodeForce[i % 3u];
        sf = SetNodeForces(nodeForces_.data());
    }
    if (!sf.Ok()) {
        Reset();
        return sf;
    }
    return RigFailure();
}


inline RigFailure RigRuntime::RunModelStages(const BuildInput& in, BuildReport* report) {
    // 顺序同 Blender 宿主 build_pipeline：分组 -> 规则 / 预设覆盖 -> 逐链开关与过滤 -> 目标 / 参考骨 / 同伴 / 朝向参考 ->
    // 自动 X2 -> X2 手动连接 -> 碰撞体 -> 世界碰撞体 -> 网格拟合 -> X4 -> 内含形状 -> 跨链目标 -> 节点掩码 -> 分组 -> 选择 -> 预检 -> 构建
    const SkeletonData& sk = *in.skeleton;
    const uint32_t n = sk.Count();
    MiyuraRigError e = NewError();
    MiyuraRigStatus st = MIYURA_RIG_OK;
    auto fail = [&](MiyuraRigStatus s2) { return MakeFailure(s2, e); };
    std::unordered_map<std::string, uint32_t> byName;
    byName.reserve(n);
    for (uint32_t i = 0; i < n; ++i) byName.emplace(sk.names[i], i);
    if ((st = miyura_rig_group_chains(ctx_)) != MIYURA_RIG_OK) return fail(st);

    MiyuraRigModelCounts mc;
    std::memset(&mc, 0, sizeof mc);
    mc.struct_size = sizeof mc;
    // 链根骨名 -> 发现序链号
    auto chainRoots = [&]() {
        std::unordered_map<std::string, uint32_t> m;
        miyura_rig_query_model_counts(ctx_, &mc);
        for (uint32_t c = 0; c < mc.chain_count; ++c) {
            MiyuraRigChainInfo ci;
            std::memset(&ci, 0, sizeof ci);
            ci.struct_size = sizeof ci;
            if (miyura_rig_get_chain_info(ctx_, c, &ci) == MIYURA_RIG_OK && ci.root_bone >= 0 && static_cast<uint32_t>(ci.root_bone) < n)
                m.emplace(sk.names[static_cast<size_t>(ci.root_bone)], c);
        }
        return m;
    };
    bool needRule = !in.ruleOverrides.empty();
    for (const ChainOverrideDef& o : in.chainOverrides) needRule = needRule || !o.ruleName.empty() || !o.presetName.empty();
    if (needRule) {
        MiyuraRigCounts cnt;
        std::memset(&cnt, 0, sizeof cnt);
        cnt.struct_size = sizeof cnt;
        miyura_rig_query_counts(ctx_, &cnt);
        auto textOf = [&](bool rule, uint32_t i) {
            size_t need = 0;
            if (rule) miyura_rig_get_rule_text(ctx_, i, MIYURA_RIG_RULE_TEXT_NAME, 0, nullptr, 0, &need);
            else miyura_rig_get_preset_text(ctx_, i, MIYURA_RIG_PRESET_TEXT_NAME, nullptr, 0, &need);
            std::string nm(need + 1, '\0');
            const MiyuraRigStatus s3 = rule ? miyura_rig_get_rule_text(ctx_, i, MIYURA_RIG_RULE_TEXT_NAME, 0, &nm[0], nm.size(), &need)
                                            : miyura_rig_get_preset_text(ctx_, i, MIYURA_RIG_PRESET_TEXT_NAME, &nm[0], nm.size(), &need);
            nm.resize(s3 == MIYURA_RIG_OK ? need : 0);
            return nm;
        };
        std::unordered_map<std::string, int32_t> ruleByName, presetByName;
        for (uint32_t r = 0; r < cnt.rule_count; ++r) ruleByName.emplace(textOf(true, r), static_cast<int32_t>(r));
        for (uint32_t r = 0; r < cnt.preset_count; ++r) presetByName.emplace(textOf(false, r), static_cast<int32_t>(r));
        for (const auto& rc : chainRoots()) {
            for (const ChainRuleOverride& o : in.ruleOverrides) {
                if (rc.first != o.rootBone) continue;
                auto it = ruleByName.find(o.ruleName);
                if (it != ruleByName.end()) miyura_rig_set_chain_group(ctx_, rc.second, it->second);
            }
            for (const ChainOverrideDef& o : in.chainOverrides) {
                if (rc.first != o.rootBone) continue;
                auto r = ruleByName.find(o.ruleName);
                if (!o.ruleName.empty() && r != ruleByName.end()) miyura_rig_set_chain_group(ctx_, rc.second, r->second);
                auto p = presetByName.find(o.presetName);
                if (!o.presetName.empty() && p != presetByName.end()) miyura_rig_set_chain_preset(ctx_, rc.second, p->second);
            }
        }
        if ((st = miyura_rig_group_chains(ctx_)) != MIYURA_RIG_OK) return fail(st);
    }
    const std::unordered_map<std::string, uint32_t> roots = chainRoots();
    auto chainOf = [&](const std::string& r) -> int32_t {
        auto it = roots.find(r);
        return it == roots.end() ? -1 : static_cast<int32_t>(it->second);
    };
    auto missing = [&](const std::string& r) {
        RigFailure f = MakeFailure(MIYURA_RIG_ERR_NOT_FOUND, "chain override: no discovered chain has this root bone");
        f.boneName = r;
        return f;
    };
    std::vector<int32_t> refBones;
    for (const ChainOverrideDef& o : in.chainOverrides) {
        const int32_t c = chainOf(o.rootBone);
        if (c < 0) return missing(o.rootBone);
        const uint32_t cu = static_cast<uint32_t>(c);
        if (o.collisionEnabled >= 0) miyura_rig_set_chain_collision_enabled(ctx_, cu, o.collisionEnabled ? 1u : 0u);
        if (o.hasFilter) miyura_rig_set_chain_filter(ctx_, cu, o.group, o.ignoreMask);
    }
    for (const ChainOverrideDef& o : in.chainOverrides) {
        const uint32_t cu = static_cast<uint32_t>(chainOf(o.rootBone));
        if (!o.targetRoot.empty()) {
            const int32_t t = o.targetRoot == "-" ? -1 : chainOf(o.targetRoot);
            if (o.targetRoot != "-" && t < 0) return missing(o.targetRoot);
            if ((st = miyura_rig_set_chain_target(ctx_, cu, t, &e)) != MIYURA_RIG_OK) return fail(st);
        }
        if (!o.referenceBone.empty()) {
            auto b = byName.find(o.referenceBone);
            if (b == byName.end()) return MakeFailure(MIYURA_RIG_ERR_NOT_FOUND, "reference bone not in skeleton");
            if (refBones.empty()) refBones.assign(roots.size(), -1);
            refBones[cu] = static_cast<int32_t>(b->second);
        }
    }
    if (!refBones.empty() &&
        (st = miyura_rig_set_chain_reference_bones(ctx_, refBones.data(), static_cast<uint32_t>(refBones.size()), &e)) != MIYURA_RIG_OK)
        return fail(st);
    for (const ChainOverrideDef& o : in.chainOverrides) {
        const uint32_t cu = static_cast<uint32_t>(chainOf(o.rootBone));
        for (const CompanionDef& cd : o.companions) {
            const int32_t oc = chainOf(cd.root);
            if (oc < 0) return missing(cd.root);
            MiyuraRigCompanionRef ref{static_cast<uint32_t>(oc), cd.otherNode};
            if ((st = miyura_rig_set_chain_companions(ctx_, cu, cd.node, &ref, 1u, &e)) != MIYURA_RIG_OK) return fail(st);
        }
        for (const OrientRefDef& od : o.orientRefs) {
            MiyuraRigOrientRef r;
            std::memset(&r, 0, sizeof r);
            r.struct_size = sizeof r;
            MiyuraRigOrientTarget* tg[5] = {&r.n, &r.u, &r.d, &r.l, &r.r};
            for (int k = 0; k < 5; ++k) {
                const int32_t oc = chainOf(od.t[k].root);
                if (oc < 0) return missing(od.t[k].root);
                tg[k]->chain = static_cast<uint32_t>(oc);
                tg[k]->node = od.t[k].node;
                tg[k]->is_terminal = od.t[k].terminal ? 1u : 0u;
            }
            if ((st = miyura_rig_set_node_orient_ref(ctx_, cu, od.node, &r, &e)) != MIYURA_RIG_OK) return fail(st);
        }
    }
    for (const AutoX2Def& x : in.autoX2) {
        MiyuraRigX2SuggestOptions xo;
        std::memset(&xo, 0, sizeof xo);
        xo.struct_size = sizeof xo;
        xo.flags = x.closeLoop ? MIYURA_RIG_X2_SUGGEST_CLOSE_LOOP : 0u;
        xo.stiffness = x.stiffness;
        xo.max_stretch_ratio = x.maxStretchRatio;
        if ((st = miyura_rig_auto_x2_for_preset(ctx_, x.preset.data(), x.preset.size(), &xo, x.iterations, &e)) != MIYURA_RIG_OK)
            return fail(st);
    }
    if (!in.x2Links.empty()) {
        std::vector<MiyuraRigX2Link> links;
        for (const X2LinkDef& d : in.x2Links) {
            const int32_t a = chainOf(d.rootA), b = chainOf(d.rootB);
            if (a < 0) return missing(d.rootA);
            if (b < 0) return missing(d.rootB);
            links.push_back(MiyuraRigX2Link{static_cast<uint32_t>(a), static_cast<uint32_t>(b), d.firstDepth, d.pairCount, d.stiffness,
                                            d.maxStretchRatio});
        }
        if ((st = miyura_rig_set_x2_links(ctx_, links.data(), static_cast<uint32_t>(links.size()), &e)) != MIYURA_RIG_OK) return fail(st);
    }

    std::vector<MiyuraRigColliderPrim> prims;
    for (const ColliderDef& cd : in.colliders) {
        auto a = byName.find(cd.boneA);
        if (a == byName.end()) continue;
        MiyuraRigColliderPrim p;
        std::memset(&p, 0, sizeof p);
        p.shape = cd.shape;
        p.bone_a = a->second;
        p.bone_b = MIYURA_RIG_BONE_NONE;
        if (cd.shape == MIYURA_RIG_SHAPE_CAPSULE) {
            auto b = byName.find(cd.boneB);
            p.bone_b = b != byName.end() ? b->second : a->second;
        }
        p.group = MIYURA_RIG_GROUP_UNSPECIFIED;
        p.source = MIYURA_RIG_COLLIDER_SOURCE_USER;
        p.radius = cd.radius;
        for (int k = 0; k < 3; ++k) {
            p.point_a[k] = cd.pointA[k];
            p.point_b[k] = cd.pointB[k];
        }
        prims.push_back(p);
    }
    if ((st = miyura_rig_set_collider_prims(ctx_, prims.empty() ? nullptr : prims.data(), static_cast<uint32_t>(prims.size()), &e)) !=
        MIYURA_RIG_OK)
        return fail(st);
    if (!in.worldColliders.empty()) {
        std::vector<MiyuraRigWorldColliderPrim> wp;
        for (const WorldColliderDef& w : in.worldColliders) {
            auto a = byName.find(w.bone);
            if (a == byName.end()) continue;
            MiyuraRigWorldColliderPrim p;
            std::memset(&p, 0, sizeof p);
            p.bone_a = a->second;
            p.group = w.group;
            p.ignore_mask = w.ignoreMask;
            p.source = MIYURA_RIG_COLLIDER_SOURCE_USER;
            p.shape_hint = w.shapeHint;
            p.flags = w.layerFlags;
            p.fallback_radius = w.fallbackRadius;
            for (int k = 0; k < 3; ++k) p.dimensions[k] = w.dimensions[k];
            std::memcpy(p.world_matrix, w.worldMatrix, sizeof p.world_matrix);
            std::memcpy(p.ref_bone_world, w.refBoneWorld, sizeof p.ref_bone_world);
            wp.push_back(p);
        }
        if (!wp.empty() && (st = miyura_rig_add_world_collider_prims(ctx_, wp.data(), static_cast<uint32_t>(wp.size()), &e)) != MIYURA_RIG_OK)
            return fail(st);
    }
    // 网格拟合：Blender 口径 = 拟合开、没有世界碰撞体、且确有蒙皮（Build 里同条件下才 set_skin）
    if (in.meshFit.enabled && in.worldColliders.empty() && in.skin) {
        MiyuraRigMeshFitOptions mo;
        std::memset(&mo, 0, sizeof mo);
        mo.struct_size = sizeof mo;
        miyura_rig_mesh_fit_options_default(&mo);
        if (in.meshFit.taperedLimbs) mo.flags |= MIYURA_RIG_MESHFIT_TAPERED_LIMBS;
        mo.radius_margin = in.meshFit.radiusMargin;
        if ((st = miyura_rig_fit_mesh_colliders(ctx_, nullptr, &mo, &e)) != MIYURA_RIG_OK) return fail(st);
    }
    if (!in.x4Prims.empty()) {
        std::vector<MiyuraRigX4Prim> xp;
        for (const X4PrimDef& d : in.x4Prims) {
            MiyuraRigX4Prim p;
            std::memset(&p, 0, sizeof p);
            p.kind = d.kind;
            auto a = byName.find(d.boneA);
            auto b = byName.find(d.boneB);
            p.bone_a = a != byName.end() ? a->second : MIYURA_RIG_BONE_NONE;
            p.bone_b = b != byName.end() ? b->second : MIYURA_RIG_BONE_NONE;
            p.group = d.group;
            p.ignore_mask = d.ignoreMask;
            p.flags = d.flags;
            p.radius_a = d.radiusA;
            p.radius_b = d.radiusB;
            for (int k = 0; k < 3; ++k) {
                p.point_a[k] = d.pointA[k];
                p.point_b[k] = d.pointB[k];
            }
            xp.push_back(p);
        }
        if ((st = miyura_rig_set_x4_prims(ctx_, xp.data(), static_cast<uint32_t>(xp.size()), &e)) != MIYURA_RIG_OK) return fail(st);
    }
    for (const ChainOverrideDef& o : in.chainOverrides) {
        if (!o.contain) continue;
        MiyuraRigX4ContainmentOptions co;
        std::memset(&co, 0, sizeof co);
        co.struct_size = sizeof co;
        co.flags = o.containFlags;
        co.margin = o.containMargin;
        if ((st = miyura_rig_auto_x4_containment(ctx_, static_cast<uint32_t>(chainOf(o.rootBone)), &co, &e)) != MIYURA_RIG_OK)
            return fail(st);
    }
    for (const std::string& pn : in.autoTargetPresets) {
        MiyuraRigTargetAutoOptions to;
        std::memset(&to, 0, sizeof to);
        to.struct_size = sizeof to;
        if ((st = miyura_rig_auto_target_chains(ctx_, pn.data(), pn.size(), &to, &e)) != MIYURA_RIG_OK) return fail(st);
    }
    for (const ChainOverrideDef& o : in.chainOverrides)
        for (const NodeMaskDef& m : o.nodeMasks)
            if ((st = miyura_rig_set_collider_node_mask(ctx_, static_cast<uint32_t>(chainOf(o.rootBone)), m.collider, m.mask, &e)) !=
                MIYURA_RIG_OK)
                return fail(st);
    if ((st = miyura_rig_group_chains(ctx_)) != MIYURA_RIG_OK) return fail(st);
    MiyuraRigSelectOptions so;
    std::memset(&so, 0, sizeof so);
    so.struct_size = sizeof so;
    so.flags = in.selectFlags;
    if ((st = miyura_rig_select_colliders(ctx_, &so, &e)) != MIYURA_RIG_OK) return fail(st);
    if ((st = miyura_rig_run_preflight(ctx_, in.autoExcludePreflight ? MIYURA_RIG_PREFLIGHT_AUTO_EXCLUDE : 0u, &e)) != MIYURA_RIG_OK)
        return fail(st);
    MiyuraRigBuildOptions bo;
    std::memset(&bo, 0, sizeof bo);
    bo.struct_size = sizeof bo;
    bo.flags = (in.arcLengthSampling ? MIYURA_RIG_BUILD_SAMPLE_BY_ARC_LENGTH : 0u) | in.buildFlags;
    // 会话地面开启时自动叠加 HINGE_YIELD 与 GROUND_FINAL_CLAMP（与 Blender 宿主同口径）
    if (in.hasGround) bo.flags |= MIYURA_RIG_BUILD_HINGE_YIELD | MIYURA_RIG_BUILD_GROUND_FINAL_CLAMP;
    bo.profile_version = in.profileVersion;
    if ((st = miyura_rig_build_model(ctx_, &bo, &e)) != MIYURA_RIG_OK) return fail(st);

    miyura_rig_query_model_counts(ctx_, &mc);
    if (report) {
        report->discoveredChains = mc.chain_count;
        report->builtChains = mc.built_chain_count;
        report->skippedChains = mc.skipped_chain_count;
        report->totalNodes = mc.total_nodes;
        report->outputBones = mc.output_bone_count;
        report->colliders = mc.collider_count;
        report->preflightOverlaps = mc.preflight_overlap_count;
        report->hingeViolations = mc.hinge_violation_count;
    }
    if (mc.built_chain_count == 0)
        return MakeFailure(MIYURA_RIG_ERR_NOT_FOUND, "no physics chain was built (check naming rules / manual roots)");
    return RigFailure();
}

}  // namespace MiyuraHost
