// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 建模期的内部数据结构与各阶段入口（骨架、候选、链、碰撞体、选择、预检、构建）。
// 阶段次序与失效规则见 miyura_rig.h；所有阶段都是对 ModelState 的纯函数式变换，无全局状态。
#pragma once
#include <array>
#include <cstdint>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "errors.h"
#include "geom.h"
#include "hostconv.h"
#include "preset.h"
#include "rigext.h"
#include "rules.h"
#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"

namespace miyura_rig {

// 低于此长度的骨段 / 节点间距视为零长度（米，权威空间）。只要求 L >= 0，此值是 rig 的选择。
constexpr double kMinSegmentLength = 1e-4;
constexpr double kEndJoinMin = 5e-3;  // 末端骨之后子骨接续主干的最小距离（米）
constexpr size_t kMaxBones = 200000;
constexpr uint32_t kMaxChainsModel = 256;
constexpr uint32_t kMaxNodesModel = 512;
constexpr uint32_t kMaxCollidersPerChain = 63;
constexpr uint32_t kMaxCollisionBones = 4096;
constexpr uint32_t kNoBone = 0xFFFFFFFFu;

// ------------------------------------------------------------------ 骨架
struct Bone {
    std::string name;
    int32_t parent = -1;
    uint32_t flags = 0;
    float rest[16] = {};     // 权威空间行主序
    float head[3] = {};
    float tail[3] = {};
    double length = 0.0;     // |tail - head|（由舍入后的 float 位置算出）
    uint8_t tail_unknown = 0;  // 骨尾已判不可信、又无子骨 / 父骨方向可推断
};

struct Skeleton {
    std::vector<Bone> bones;
    std::vector<std::vector<uint32_t>> children;  // 下标升序
    std::vector<uint32_t> topo;                   // 父骨在前
    uint32_t axis_mismatch = 0, head_mismatch = 0, zero_length = 0;
    uint32_t tails_repaired = 0;  // 1 = 骨尾不可信、已按子骨修正
    int32_t first_axis_mismatch = -1, first_head_mismatch = -1;
};

bool build_skeleton(const HostConvention& conv, const MiyuraRigSkeletonDesc& in, Skeleton& out, Error& err);

// ------------------------------------------------------------------ 候选与链
struct CandidateSet {
    std::vector<uint8_t> is;         // 每根骨骼
    std::vector<uint32_t> group;     // UNSPECIFIED 或 0..15
    std::vector<uint32_t> mask;
    uint32_t count = 0;
};

struct Suggestion {
    uint32_t suggested = 0, reason = 0;
    int32_t pattern = -1;
};

struct Overrides {
    struct Group {
        int32_t preset = -2;   // -2 自动，-1 排除，>= 0 指定预设
        int32_t rule = -1;     // 改绑到的规则（分组）；-1 无
    };
    std::map<uint32_t, Group> group;                                   // 按根骨
    std::map<uint32_t, std::pair<uint32_t, uint32_t>> filter;          // 按根骨：碰撞组、掩码
    std::set<uint32_t> collision_disabled;                             // 按根骨：用户显式关闭全部碰撞的链
    std::set<uint32_t> add_roots;
    std::set<uint32_t> remove_roots;
    // 按根骨：跨链目标链（目标链根骨；gate = 构建时做静姿零穿插门禁）
    struct Target {
        uint32_t root = 0;
        bool gate = false;
    };
    std::map<uint32_t, Target> target;
    // 按（根骨, 节点）：同伴引用（目标链根骨, 目标节点），保持调用方顺序
    std::map<std::pair<uint32_t, uint32_t>, std::vector<std::pair<uint32_t, uint32_t>>> companions;
    // 按（根骨, 原语下标）：静态主碰撞体的节点排除掩码（0 不存）
    std::map<std::pair<uint32_t, uint32_t>, uint64_t> node_mask;
    // 按（根骨, 节点）：五点朝向参考，目标为（目标链根骨, 节点, is_terminal），顺序 N U D L R
    struct OrientTarget {
        uint32_t root = 0, node = 0, term = 0;
    };
    std::map<std::pair<uint32_t, uint32_t>, std::array<OrientTarget, 5>> orient;
};

struct ChainTopo {
    std::vector<uint32_t> bones;   // 主干，根骨在前
    int32_t parent_chain = -1, parent_node = -1, parent_bone = -1, anchor_bone = -1;
    uint32_t skip_reason = 0;
    uint32_t flags = 0;
    bool tail_node = true;         // 默认构建：末骨有长度 -> 多一个尾端节点
    uint32_t node_count = 0;       // 默认构建下的节点数
    // 分组
    uint32_t group_source = 0;
    int32_t rule_index = -1, pattern_index = -1;
    uint32_t pattern_kind = 0, side = 0, side_conflict = 0;
    int32_t preset_index = -1;     // 生效预设（-1 无）
    // 碰撞滤波
    uint32_t filter_group = MIYURA_RIG_GROUP_UNSPECIFIED, filter_mask = 0;
    bool collision_enabled = true;  // false = 本链完全关闭主碰撞体 / X4 / X9 与预检
    // PMX 链内滤波不一致时：各骨刚体的掩码（下标 = 链骨序号）；空 = 链内一致。决定每个碰撞体的起始节点（C1 min_node）
    std::vector<uint32_t> node_filter_mask;
    // 宿主覆盖的节点碰撞半径（权威单位，下标 = 节点序号，长度 = node_count）；空 = 全部取预设曲线；< 0 = 该节点取预设
    std::vector<float> node_radius;
    // node_radius 的不可变原值（宿主覆盖或蒙皮截面给出）。select_colliders 每次都从它重新算出 node_radius（间隙截断只改 node_radius），
    // 反复选择碰撞体因而幂等。写入方应同时写两者；只写 node_radius（长度与 raw 不同）时，下次选择把它当作原值收下。
    std::vector<float> node_radius_raw;
    // H1（long_hair / ponytail）链由 mesh_fit_chain_radii 记录的 q50 核心截面半径（[8, 22] mm）；
    // 空表示未区分（使用 base_r 原逻辑，非 H1 链与既有单测逐位不变）。
    // 阶段 ② 以 0.65 * core 计算 r_floor，使 H1 相对 q50 的增量优先在静姿狭缝回退，不反噬 MESH_FIT 肩/胸体。
    std::vector<float> node_radius_core;
    bool node_radius_margin_expanded = false;  // node_radius 已含预设 collision_margin 外扩（防止反复选择污染 raw）
    bool node_radius_derived = false;          // node_radius 由 select_colliders 派生（确保反复选择幂等）
    // 蒙皮推导的下摆延伸长度（米，权威空间）：末骨权重 >= 0.2 的顶点沿末段方向投影 q90 > 1.3 L_last 时
    // 为 clamp(q90 - L_last, 0, L_last)，否则 -1。由 mesh_fit_chain_radii 写入，X12 auto_ext_length 读取。
    float hem_ext = -1.0f;
    // 蒙皮推导的节点椭圆截面半轴（米；下标 = 节点序号，长度 = node_count；< 0 未知）。
    // 节点 i 取骨 bones[min(i, n-1)] 的静止标架第 0 / 2 列方向上权重 >= 0.2 顶点横向投影的 q75；X4 AUTO_X4_SECTION 读取。
    std::vector<float> section_ax, section_az;
};

// 链末骨的有效骨尾：恰有一个子骨、子骨头部离本骨头部 >= kMinSegmentLength、且几何骨尾背向该子骨头部（夹角余弦 < 0）时
// 取子骨头部（整骨架修正的局部版：骨架整体未判不可信、个别末骨骨尾反向的 VRM / FBX）；否则原骨尾。只改几何，不改节点数。
void chain_last_tail(const Skeleton& sk, uint32_t bone, float out[3]);
// 末骨有长度（> kMinSegmentLength）且不是末端标志骨 -> 尾端节点（位置取 chain_last_tail）
std::vector<Vec3f> chain_node_positions(const Skeleton& sk, const ChainTopo& c, bool terminal_mode);

struct BoneClassification;
struct BodyFrame;
// [T2] bc 非空且有效（蒙皮已交、拓扑模式）时候选只取 SECONDARY 并剥掉零权重挂点父骨；否则用最小回退（动画标志 + 通用名字提示）。
void suggest_candidates(const Skeleton& sk, const RuleSet& rules, const BoneClassification* bc, const BodyFrame* frame,
                        std::vector<Suggestion>& out);

// link 非空（PMX 模式）：link[b] = 1 表示骨 b 与其父骨之间“连通”；候选骨 b 的 link 为 0 时成为新链根，且链只沿连通边延伸。
void discover_chains(const Skeleton& sk, const CandidateSet& cand, const Overrides& ov, const RuleSet& rules,
                     std::vector<ChainTopo>& chains, const std::vector<uint8_t>* link = nullptr);

// 分组（4.2 + 拓扑兜底 + 手动覆盖）。默认预设名：先找 "default"，再找 "accessory"。
// [T2] 名字不命中的链统一走几何分类器（classify.cpp）；frame 非空且有效时用蒙皮包围盒的身高与体轴。
void group_chains(const Skeleton& sk, const RuleSet& rules, const PresetSet& presets, const Overrides& ov,
                  std::vector<ChainTopo>& chains, const BodyFrame* frame = nullptr);

// 跨锚点统一裙环分组（auto_x2_for_preset 用；P2 起 G10 / C11 复用）。取预设名为 preset_name 的活跃链
// （skip = 0、>= 2 个节点；frame 有效且识别出人形时排除锚点在头 / 臂宿主区的链），不论锚点是躯干、腿根还是各自的静态挂点，
// 按链根高度（体型向上轴 ey）单链聚类：相邻高度差 <= 0.15 H 的链归为同一环；环内按环中心（链根水平均值）的方位角排序
// （象限 + 叉积，平局按链号）。frame 无效时向上轴取权威 +Y、H 取骨头沿向上轴的跨度。返回的每个环链数 >= 1，环按其最小链号升序。
std::vector<std::vector<uint32_t>> collect_skirt_rings(const Skeleton& sk, const std::vector<ChainTopo>& chains,
                                                       const PresetSet& presets, const std::string& preset_name,
                                                       const BodyFrame* frame, bool terminal_mode, bool any_zone = false);

// ------------------------------------------------------------------ 碰撞体
struct Prim {
    uint32_t shape = 0, bone_a = 0, bone_b = kNoBone, group = MIYURA_RIG_GROUP_UNSPECIFIED, mask = 0, source = 0;
    float radius = 0.0f;
    float a[3] = {}, b[3] = {};
    float fit_radius = -1.0f;  // 网格拟合的原始半径（>= 0 仅 MESH_FIT）；预检收紧从它开始
    bool secondary = false;  // 二级环境层（世界碰撞体 LAYER_SECONDARY）：构建进 secondary_env_colliders
    bool pmx_filter_inherited = false;  // group/mask 沿用自被跳过的 PMX 静态刚体；对链锚点祖先骨免除掩码剔除（内部字段，不进 ABI）
};

bool convert_colliders(const HostConvention& conv, const Skeleton& sk, const MiyuraRigColliderPrim* in, uint32_t n,
                       std::vector<Prim>& out, Error& err);

struct SelEntry {
    uint32_t collider = 0, status = 0;
    float distance = 0.0f;
    uint32_t min_node = 0;  // 碰撞体对该链生效的起始节点（core C1：点碰撞节点 >= min_node，线段 s >= min_node）；选择阶段算出
    float radius_override = -1.0f;  // 按链局部拟合体有效半径（< 0 表示沿用 prims[collider].radius），禁止改写全局 Prim::radius
    uint8_t root_exit = 0;  // ROOT_EXIT 候选（core ref_flags 位 0）：0 无；1 一般规则；2 闭合裙环（min_node 由 0 抬到 1）。builder 无 DISABLE_AUTO_ROOT_EXIT 时写入，有则不写且 2 还原 min_node = 0
};
struct ChainSel {
    std::vector<SelEntry> entries;
    uint32_t kept = 0, dropped[7] = {0, 0, 0, 0, 0, 0, 0};
    bool empty_after_filter = false;
};
struct PreEntry {
    uint32_t chain, node, collider;
    float depth;
};

// 对已分组的链选择碰撞体（每条可构建的链一份；被跳过的链也算，便于报告）。
// 选择阶段按链局部消解静止间隙，严禁修改全局共享 Prim::radius：
//  0. node_radius 从 node_radius_raw 重新算出（幂等）；
//  1. 每个保留碰撞体求起始节点 min_node（MESH_FIT：k == 0 按完整 fit_radius、k >= 1 按 0.65 * fit_radius；非 MESH_FIT 维持既有逻辑）；
//  2. 节点半径消解：对 MESH_FIT 原语针对完整 fit_radius 先回退 collision_margin，再二分收缩 node_radius 至 kFloor（0.004 m）；
//  3. 按链局部拟合体缩容：写入 SelEntry::radius_override（下限 0.65 * fit_radius，同时查点与骨段），不同链互不连坐。
// run_preflight 因此只读诊断（AUTO_EXCLUDE 只改选择状态，不改半径）。
void select_colliders(const Skeleton& sk, std::vector<ChainTopo>& chains, std::vector<Prim>& prims, uint32_t flags,
                      const PresetSet& presets, std::vector<ChainSel>& out, const BodyFrame* frame = nullptr);
// 选择末步：ROOT_EXIT 自动候选（core），只用几何、拓扑与预设类别，不看骨名。仅 collision_mode == 2 的链、保留的非平面体
// （形状 1 / 2 / 4 / 5），R = r_1（节点 1 半径）：
//  (A) 一般规则：min_node == 1、根点 p0 在体内（inside(p0, R)）、首游离点 p1 不在体内 → root_exit = 1；
//  (B) 闭合裙环（取代 ）：skirt 预设经 collect_skirt_rings 分环、>= 4 链且中段节点绕体型向上轴的方位最大缝隙 <= 140°；
//      环内链 min_node == 0 的配对满足“根段间隙 < 0、p1 不在体内、p0 在体内”四条件时 → min_node = 1 且 root_exit = 1（从不输出裸 min_node = 1）。

// 每条链节点 0..N-1 的采样半径：预设曲线，被宿主覆盖（node_radius >= 0）的节点取覆盖值；跳过 / 无预设的链为空。预检与选择共用。
std::vector<std::vector<float>> chain_sample_radii(const std::vector<ChainTopo>& chains, const PresetSet& presets);

// 静止位置 p、半径 rp 的球是否压入碰撞原语（与预检同一判据）
bool point_overlaps_prim(const Skeleton& sk, const Prim& pr, const double p[3], double rp);
// 预检：只读诊断，radii 取 chain_sample_radii（节点半径已在选择阶段截断）。auto_exclude 时把命中的碰撞体从该链剔除（DROP_PREFLIGHT）。
void run_preflight(const Skeleton& sk, const std::vector<ChainTopo>& chains, const std::vector<Prim>& prims,
                   const std::vector<std::vector<float>>& radii, bool auto_exclude, std::vector<ChainSel>& sel,
                   std::vector<PreEntry>& out);

// ------------------------------------------------------------------ 构建
struct OutSlot {
    uint32_t bone, model_chain, node, flat_node;
    float node_to_bone[16];
};
struct Layout {
    uint32_t src_chain, node_count, first_flat_node, first_rest_pose;
    int32_t external_index, terminal_index;
    uint32_t first_out_slot, out_slot_count;
};
struct HingeViol {
    uint32_t chain, node, axis;
    float rest_angle, limit_min, limit_max;
    uint32_t widened;
};

// C3 稳定域筛查条目（对应 MiyuraRigC3ScreenEntry）
struct C3Entry {
    uint32_t chain, node, flags, flags_h2;
    float D, h_screen, k, d, B, margin_b, margin_hk, margin_hk_h2;
    float k_after, d_after, B_after, margin_b_after, margin_hk_after, scale_k, scale_d;
};

struct BuiltModel {
    std::vector<MiyuraChainDesc> chains;
    mutable std::vector<MiyuraChainDescEx> chains_ex;  // desc_ex.chains 实际指向（步长 sizeof(MiyuraChainDescEx)，现为 200 字节）；sync_core_desc 由 chains / min_node / chain_flags 刷新
    std::vector<std::vector<uint8_t>> min_node;        // 每链各主碰撞体的起始节点（与 prim 并行）
    std::vector<uint32_t> chain_flags;                 // 每链的 MiyuraChainDescEx::flags（默认 ZERO_INJECT | PASSIVE_STIFF，按需叠加 C4/C5）
    std::vector<std::vector<MiyuraNodeDesc>> nodes;
    std::vector<std::vector<MiyuraStaticCollider>> prim;
    std::vector<std::vector<MiyuraStaticCollider>> sec;  // 每链二级环境碰撞体（空 = 无，与相同）
    mutable MiyuraModelDesc desc{};     // 对外 get_model：chains 指向 152 字节连续数组 chains
    mutable MiyuraModelDesc desc_ex{};  // 内部交给核心：chains 指向 176 字节连续数组 chains_ex（C1/C2）
    std::vector<int32_t> model_of_src;       // 发现序 -> 模型链
    std::vector<uint32_t> src_of_model;
    std::vector<int32_t> external_parent;    // 紧凑外部父下标 -> 骨骼（-1 原点）
    std::vector<uint32_t> collision_bones;
    std::vector<OutSlot> slots;
    std::vector<Layout> layout;
    std::vector<float> rest_poses;
    std::vector<HingeViol> hinge;
    std::vector<std::vector<float>> rest_theta0, rest_theta1;  // 每模型链静止铰链角（下标 = 节点，0 未用）；仅直接构建填写，资产模式为空
    std::vector<std::vector<uint32_t>> model_bones;  // 每条模型链的主干骨骼（= 输出骨骼）
    // 扩展：启用集合（编号升序）的参数块与核心扩展选择。ext_sel[i].params 指向 ext_blocks[i].bytes。
    struct ExtBlockOut {
        uint32_t id = 0, version = 0;
        std::vector<uint8_t> bytes;
    };
    const ExtRegistry* reg = nullptr;
    std::vector<ExtBlockOut> ext_blocks;
    std::vector<MiyuraExtensionSelection> ext_sel;
    uint32_t total_nodes = 0, total_terminals = 0, skipped = 0;
    std::vector<C3Entry> c3;
    // [，rig ABI 1.3] 角色资产导出 / 读入
    uint32_t profile_version = MIYURA_PROFILE_VERSION_1;  // 直接构建恒为 1；资产模式取资产记录值
    std::vector<uint8_t> has_radial;                      // 每模型链：径向铰链滚转方向（构建时记下，导出写 editor 区）
    std::vector<Vec3f> radial;
    std::vector<uint32_t> retention_k;                    // 每模型链（资产透传；空 = 全 0）
    std::vector<std::vector<uint8_t>> ref_flags;          // 每模型链各主碰撞体（资产透传；空 = 全 0）
    std::vector<std::vector<uint64_t>> node_mask;         // 每模型链各主碰撞体的节点排除掩码（空 = 全 0）
    std::vector<uint8_t> tail_node;                       // 每模型链 ChainTopo::tail_node（导出写 editor）
    uint32_t build_flags = 0;                             // 构建位（TERMINAL_LAST_BONE 影响节点几何；导出写 editor）
    bool from_asset = false;                              // 资产模式：以下各项来自 .miyura（湍流代替 ctx 预设给会话）
    std::vector<uint8_t> asset_has_wind;
    std::vector<WindParams> asset_wind;
    std::vector<std::string> asset_group, asset_preset, asset_source;  // 界面标签（原样再导出）
    std::vector<uint8_t> asset_collision_enabled;         // 资产模式每链 collision_enabled（默认 1）
    uint32_t asset_rig_abi_major = 0, asset_rig_abi_minor = 0;  // 资产原 editor.miyura_rig.rig_abi（保持旧 1.3 资产再导出逐字节不变）
    bool asset_has_mesh_fit = false;                      // 资产模式可选 editor.miyura_rig.mesh_fit 元信息
    float asset_mesh_fit_quantile = 0.75f;
    float asset_mesh_fit_margin = 0.0f;
    uint32_t asset_abi_major = 0, asset_abi_minor = 0;    // 资产记录的核心 ABI
    uint32_t asset_rest_warn = 0;                         // 静止几何偏差在 [warn, fail) 的项数
    float asset_rest_max_dev = 0.0f;                      // 最大静止几何偏差（权威米）
    uint32_t asset_info_flags = 0;                        // MiyuraRigAssetInfo.flags
    uint32_t c3_clamped = 0, c3_near_neutral = 0, c3_screened = 0, c3_skipped = 0;
    bool x9_skipped_pair_limit = false;
    // 每模型链：构建后生效的目标链（发现序，-1 无）、是否被静姿门禁跳过；同伴引用（按节点序拼接，节点描述指向这里）
    std::vector<int32_t> target_src;
    std::vector<uint8_t> target_gated;
    std::vector<std::vector<MiyuraCompanionRef>> comp;  // X9 自动配置因骨段对数超上限而整体跳过（miyura_rig_query_model_counts 的 x9_skipped_pair_limit）
};

struct BuildOptions {
    uint32_t flags = 0;
    float c3_screen_h = 1.0f;               // C3 筛查步长 h_s
    uint32_t profile_version = 1;           // 核心行为档案（1 / 2）

    const ExtRegistry* registry = nullptr;  // nullptr = 默认注册表（测试可注入）
};

struct ModelState;
bool build_model(const ModelState& st, const PresetSet& presets, const BuildOptions& opt, BuiltModel& out, Error& err);

// 输出槽位（直接构建与资产读入共用）。要求 m.layout、m.model_bones 已就位；frames[mi][k] 为节点世界静止帧。
void build_out_slots(const Skeleton& sk, const std::vector<std::vector<Mat>>& frames, BuiltModel& m);

// 预设的碰撞半径曲线按节点序号采样（预检用）；N = 节点总数
bool sample_radii(const Preset& p, uint32_t n, std::vector<float>& out);

// 组装带扩展的核心实例配置（模型与扩展选择指向 m 内部缓冲，m 须比 cfg 活得久）。
void link_companions(BuiltModel& m);  // 节点描述的 companions 指向 m.comp（按节点序拼接）
void sync_core_desc(const BuiltModel& m);  // 由 chains / min_node 刷新 chains_ex 与 desc（交给核心前调用）
void fill_core_config(const BuiltModel& m, uint32_t run_mode, const MiyuraTimeAdapterConfig& ta, MiyuraInstanceConfig& cfg);

// 用核心 miyura_validate_config（含扩展）验证；失败时用 MiyuraErrorDetail 把链 / 节点 / 扩展 field_code /
// element_index 映射回发现序链号、骨骼名、扩展名，以及（presets 非空时）预设名与 JSON 路径。
bool validate_with_core(const ModelState& st, const BuiltModel& m, Error& err, int32_t* core_status_out = nullptr,
                        const PresetSet* presets = nullptr);

// ------------------------------------------------------------------ 状态
MiyuraRigMeshFitOptions mesh_fit_default_options();

// 最近一次蒙皮网格拟合的结果（调试 / 界面显示用；碰撞体列表被替换或骨架变化时作废）
struct MeshFitState {
    bool valid = false;
    MiyuraRigMeshFitInfo info{};
    std::vector<MiyuraRigMeshFitEntry> entries;
    MiyuraRigMeshFitOptions last_opts = mesh_fit_default_options();  // 最近一次拟合选项（导出非默认 editor.mesh_fit 用）
    void clear() {
        valid = false;
        info = MiyuraRigMeshFitInfo{};
        entries.clear();
        last_opts = mesh_fit_default_options();
    }
};

// 蒙皮数据（miyura_rig_set_skin）：原样深拷贝宿主输入（positions 按宿主约定的元素类型保存），另存权威空间坐标
struct SkinData {
    bool valid = false;
    uint32_t vertex_count = 0;
    std::vector<uint8_t> positions_raw;          // 宿主元素类型（float / double）× 3 × vertex_count
    std::vector<uint32_t> primary_bone;          // 可空
    std::vector<uint32_t> weight_offsets, weight_bones;
    std::vector<float> weights;
    std::vector<uint32_t> mesh_id;               // 每顶点网格编号，可空
    std::vector<float> pos_auth;                 // 权威空间（米、+Y 向上）坐标 × 3
    // 复原成网格拟合的输入视图（指针指向本结构内部，需比返回值活得久）
    MiyuraRigMeshFitInput as_input() const;
    void clear() { *this = SkinData(); }
};

// 通用骨架分类（重构阶段 2 产出，阶段 3 消费）。空 = 未分类（消费方须回退到旧行为）。
enum BoneClass : uint8_t {
    BONE_CLASS_UNKNOWN = 0,
    BONE_CLASS_BODY_MAJOR = 1,   // 身体结构主骨：脊柱 / 盆 / 胸 / 颈 / 头、大臂 / 前臂 / 手、大腿 / 小腿（拟合身体胶囊的白名单）
    BONE_CLASS_BODY_MINOR = 2,   // 身体次要骨：手指、脚趾、面部 / 眼、扭转 / 肌肉辅助骨（不成链、不单独拟合；权重并入 body_host）
    BONE_CLASS_NONPHYSICAL = 3,  // 死枝 / 控制器 / IK / 无蒙皮辅助骨
    BONE_CLASS_SECONDARY = 4,    // 次级森林：物理链候选（头发、裙摆、饰品、胸）
};
struct BoneClassification {
    bool valid = false;
    std::vector<uint8_t> cls;          // 每骨 BoneClass
    std::vector<int32_t> body_host;    // BODY_MINOR 骨的权重并入目标（BODY_MAJOR 骨下标），其余 -1
    void clear() { *this = BoneClassification(); }
};

// [T2] 分类附带的体型参数与每骨蒙皮统计（与 bone_class 同时计算、同时作废；bone_class.valid 才可信）
struct BodyFrame {
    bool valid = false;        // 已算出身高 / 中面
    bool human = false;        // 识别出人形（头 + 双腿）
    bool has_forward = false;  // 由面部骨估出水平前向（fx, fz）
    // 体型坐标系 = 权威空间的一组正交基：x = ex·p（横向），y = ey·p（向上，= 宿主传入的世界向上轴），z = ez·p。
    // 取代 T2 的 up / sgn / lat 与 12 种朝向穷举：向上由宿主给定（miyura_rig_set_world_up），横向由骨架水平主轴确定。
    double ex[3] = {1, 0, 0}, ey[3] = {0, 1, 0}, ez[3] = {0, 0, 1};
    double ymin = 0, H = 0, xmid = 0, cz = 0, fx = 0, fz = 0;  // 以下均在体型坐标系里；cz = 躯干中心的 z，(fx, fz) = 前向
    std::vector<uint32_t> own;  // 每骨蒙皮顶点数（权重 > 0.05）
    std::vector<float> cen;     // 每骨加权蒙皮质心 × 3（体型坐标系；own < 3 时为骨头位置）
    // 每骨的身体宿主区：0 未知 / 1 头（头骨及其面部附属）/ 2 臂（臂根及其子树）/ 3 其余身体。
    // BODY_MINOR 按 body_host 归并，非身体骨沿父链继承；仅识别出人形时填写（否则为空）。
    std::vector<uint8_t> zone;
    // 每骨是否属于 classify_skeleton 识别出的腿根（leg_roots）及其全部子树：1 是 / 0 否。与 zone 同生同灭，
    // 仅识别出人形时填写（否则为空）；供 mesh_fit_run 纯拓扑判定人形上半身（内部字段，不进 ABI）。
    std::vector<uint8_t> in_leg;
    void clear() { *this = BodyFrame(); }
};

// 热更新用：上一次构建里 X9 自动配置的链级掩码与 first_depth（按发现序链号）。载入预设重新派生时据此锁定，
// 只重算半径倍率，避免 session_update_params 因拓扑字段变化被拒。重新派生的构建结束后即清除。
struct X9LockEntry {
    uint32_t src_chain = 0, group = 0, collide = 0, first = 1;
};
struct X9Lock {
    std::vector<X9LockEntry> entries;
};

struct ModelState {
    bool has_conv = false;
    HostConvention conv;
    bool has_skel = false;
    Skeleton skel;
    bool has_cand = false;
    CandidateSet cand;
    std::vector<Suggestion> sugg;
    Overrides ov;
    bool chains_valid = false, grouped = false;
    std::vector<ChainTopo> chains;
    bool has_prims = false;
    std::vector<Prim> prims;
    bool sel_valid = false, pre_valid = false;
    uint32_t sel_flags = 0;
    // 最近一次成功的构建 / 预检参数：载入规则或预设后用于自动重新派生（见 miyura_rig.h 的热更新约定）
    bool had_built = false, had_pre = false;
    uint32_t last_build_flags = 0, last_pre_flags = 0;
    float last_c3_screen_h = 1.0f;  // 与 last_build_flags 配套，自动重新派生时沿用
    std::vector<ChainSel> sel;
    std::vector<PreEntry> pre;
    bool built_valid = false;
    std::unique_ptr<BuiltModel> built;
    // 阶段 3 宿主输入（不透明存储，由各自模块解释；invalidate_* 不清除它们）
    std::shared_ptr<void> hostin_x24;   // X2 连接配对、X4 扩展碰撞原语（rig/src/hostin_x24.h）
    std::shared_ptr<void> hostin_x510;  // X5 每链参考骨、X10 相关设置（rig/src/hostin_x510.h）
    std::shared_ptr<void> hostin_phys;  // 物理刚体拓扑（rig/src/physics_rig.h）；依赖骨架下标，骨架 / 约定变化时清除
    MeshFitState meshfit;
    bool has_world_up = false;      // miyura_rig_set_world_up：宿主空间的世界向上轴（未设 = 权威空间 +Y）
    double world_up_host[3] = {0, 1, 0};
    // miyura_rig_set_armature_world：建模期骨架对象世界矩阵。只取均匀缩放 s 换算骨架局部静态几何（unit_scale * s、不减原点）；
    // 正交化旋转与平移只用于派生体型向上轴与 PMX 刚体 ref_bone_world 全零时还原参考骨世界矩阵，不并入 bone.rest。
    bool has_armature_world = false;
    double armature_scale = 1.0;
    double arm_auth[12] = {1, 0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 0};  // 权威空间 [R 行主序 3x3 | t（米，已减参考原点）]
    bool has_arm_up = false;          // 由 arm_world 派生的体型向上轴（优先级低于显式 set_world_up）
    double arm_up_host[3] = {0, 1, 0};  // 宿主骨架局部方向 R_A^T * 宿主世界向上轴
    HostConvention conv_arm;          // 骨架局部输入用约定（has_armature_world 时 unit_scale * s、origin = 0）
    const HostConvention& arm_conv() const { return has_armature_world ? conv_arm : conv; }
    const double* arm_rest_world() const { return has_armature_world ? arm_auth : nullptr; }
    void clear_armature_world() {
        has_armature_world = has_arm_up = false;
        armature_scale = 1.0;
        conv_arm = conv;
    }
    SkinData skin;                  // miyura_rig_set_skin；骨架 / 约定变化时清除
    BoneClassification bone_class;  // 候选建议 / 链发现（拓扑模式）前计算；骨架 / 蒙皮变化时清除
    BodyFrame frame;                // [T2] 与 bone_class 同生同灭
    X9Lock x9_lock;                 // 见 X9Lock
    ExtInstanceSettings ext_inst;  // 实例级扩展设置与显式启用（改动使构建结果作废；不随骨架 / 链失效）

    // 各阶段失效
    void invalidate_from_skeleton() {
        hostin_phys.reset();
        meshfit.clear();
        skin.clear();
        bone_class.clear();
        frame.clear();
        had_built = had_pre = false;
        has_cand = false; sugg.clear(); chains_valid = grouped = false; chains.clear(); has_prims = false; prims.clear();
        invalidate_from_chains();
    }
    void invalidate_from_chains() { sel_valid = pre_valid = false; sel.clear(); pre.clear(); built_valid = false; built.reset(); }
};

}  // namespace miyura_rig
