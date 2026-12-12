// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// [T2] 不依赖骨名的通用骨架分类与链预设几何分类。
// 1) 死枝：子树有效蒙皮顶点数（权重 > 0.05）< 3 -> NONPHYSICAL。
// 2) 人形：厚子树（>= 3% 蒙皮权重）里找头（中面、0.72~0.93 H）、一对腿（落地、镜像）、一对臂（横向伸出），
//    其祖先链与肢体内的厚骨为 BODY_MAJOR；肢体内与头 / 躯干上的短小附属（手指、脚趾、扭转骨、面部骨）为 BODY_MINOR。
// 3) 其余 -> SECONDARY；未识别出人形时静态道具全部 NONPHYSICAL（除非有动画标志或命中通用物理命名提示）。
// 所有阈值集中在下面的命名常量里，报告里的“阈值清单”即这一段。
#include "classify.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <limits>

#include "hostconv.h"
#include "names.h"

namespace miyura_rig {

namespace {

// ---- 蒙皮统计
constexpr double kVertWeight = 0.05;       // 蒙皮条目计入顶点数的权重下限（A2）
constexpr double kThick = 0.03;           // “厚子树”：子树蒙皮权重占全模型 >= 3%
// ---- 人形识别（均为身高 H 的比例；y 取自骨头位置）
constexpr double kMidBand = 0.08;         // 躯干中面带：|x - x_mid| < 0.08 H（A2）
constexpr uint32_t kHeadOwnDiv = 4;  // 头：自身蒙皮顶点数 >= 候选中最大者的 1/4
constexpr double kHeadYLo = 0.72, kHeadYHi = 0.93;  // 头骨高度带（A2 为 0.78~0.92，放宽以容纳大头身比例）
constexpr double kLegYLo = 0.30, kLegYHi = 0.70;    // 大腿根高度带（A2 为 0.40~0.58，放宽以容纳低 / 高腰骨架）
constexpr double kLegFoot = 0.15;                   // 腿的子树最低点 < 0.15 H（A2 为 0.12）
constexpr double kLegDxLo = 0.005, kLegDxHi = 0.20; // 腿根偏离中面的范围
constexpr double kLegBelowHead = 0.30;              // 双腿蒙皮质心比头的蒙皮质心至少低 0.30 H
constexpr double kLegMirrorY = 0.05;                // 双腿根高度差上限（A2 为 0.04）
constexpr double kSideTol = 0.03;                   // 肢体子树允许越过中面的量
constexpr double kArmYLo = 0.55, kArmYHi = 0.95;    // 臂根高度带（A2 为 0.68~0.86，放宽）
constexpr double kArmThick = 0.015;                 // 臂候选的子树蒙皮权重占比下限（袖 / 肩扭转骨分走权重的上臂可 < 3%）
constexpr double kArmReach = 0.10;                  // 臂子树横向伸出 > 0.10 H（A2 为 0.20，A 姿势手腕只有约 0.12 H）
// ---- 身体附属（BODY_MINOR）
constexpr double kLimbMinorReach = 0.22;  // 肢体内非厚骨子树到宿主骨头的最大距离 < 0.22 H（手指 / 脚趾 / 扭转骨）
constexpr uint32_t kLimbMinorBones = 4;  // 肢体内附属子树的骨数上限（手指 / 脚趾 3 节；更长的挂饰 / 披风是次级）
constexpr double kTipDom = 0.3;           // 末梢主导顶点：对末梢骨的归一权重 > 0.3
constexpr double kFaceReach = 0.03;       // 紧凑点云：蒙皮点云到骨头的 90 分位距离 < 0.03 H（只作嵌入判据的前置条件，不再单独判面部）
constexpr double kEmbedMin = 0.50;        // 空间嵌入：末梢周围不属于本子树的顶点占比 >= 此值
constexpr double kEmbedR = 0.012;         // 空间嵌入邻域半径：0.012 H
constexpr size_t kEmbedSamples = 48;      // 每个子树最多抽样的末梢顶点数
constexpr uint32_t kFaceMaxBones = 3;
constexpr uint32_t kHeadCavityMaxBones = 6;   // 头壳严格内腔剔除的骨数上限（覆盖 4–6 节口腔舌骨）
constexpr uint32_t kHeadShellMinVerts = 12;   // 构造头壳参考椭球的最少头骨顶点数
constexpr double kHeadShellMinAxis = 0.02;    // 头壳参考椭球各半轴下限（H 比例）
constexpr double kHeadCavitySpan = 0.06;      // 内腔子树相对根骨头的最大跨度上限（H 比例）
constexpr double kHeadCavityBoneE = 0.85 * 0.85;   // 全骨 head/tail 椭球二次型上限 0.7225
constexpr double kHeadCavityVertE = 0.88 * 0.88;   // 蒙皮顶点 90 分位椭球二次型上限 0.7744
constexpr double kHeadCavityReach90 = 0.045;       // 内腔子树点云 90 分位半径上限（H 比例）
constexpr double kHeadCavityChinFrac = 0.05;       // 下巴底面之上余量比例
constexpr double kHeadCavityTopFrac = 0.15;        // 头壳中心之上允许上限（半轴比例）
// ---- [②] 头上的前发 / 眼骨
constexpr double kHangCos = 0.5;              // 垂挂链：线性 >= 2 节，根骨头 -> 末骨尾与向下方向夹角余弦 >= 此值，不走紧凑嵌入 / 下颌两条面部规则
constexpr double kEyeRigid = 0.99;            // 眼骨：子树顶点中刚性绑定（子树内归一权重 >= 0.999）的占比下限
constexpr double kEyeShellE = 1.1;            // 眼骨：顶点头壳椭球二次型 90 分位上限（贴着或在头壳内）
constexpr double kEyeEmbed = 0.45;            // 眼骨：末梢嵌入度下限（眼球嵌在脸网格里；耳饰 <= 0.44）
constexpr double kEyeRadial = 0.6;            // 眼骨：顶点质心相对头壳中心的水平归一径向 >= 此值（头壳前缘）
// ---- 腿根裙摆豁免
constexpr double kSkirtDropLen = 0.03;                // 下垂向量长度下限（H 比例）
constexpr double kSkirtDropCos = 0.35;                // 下垂向量与向下方向的余弦下限（排除水平扭转 / 矫正骨、前向护膝骨）
constexpr uint32_t kSkirtRingMin = 4;                 // 无名裙环兜底：同类下垂子树条数下限（方位覆盖 >= 180°）
constexpr double kPi = 3.14159265358979323846;
constexpr double kHelperBodyFrac = 0.45;  // 躯干 / 腿根上的皮肤辅助骨：子树蒙皮顶点的主骨权重占比 >= 此值
constexpr double kHelperOff = 0.06;       //   且蒙皮质心到自己骨头 < 0.06 H
constexpr double kJointDist = 0.012;  // 小子树的骨头与某个 BODY_MAJOR 骨的骨头重合（< 0.012 H）= 关节辅助骨（膝 / 肘 / 腋）
constexpr double kAxisDist = 0.025;             // 小子树的骨头都贴着某段 BODY_MAJOR 父子骨连线（< 0.025 H）= 扭转骨（同轴单节旁支，A2 为 0.03 H）
constexpr uint32_t kSkelLimbBones = 3;  // 骨架模式：肢体 / 躯干骨的子树至少 3 节
constexpr double kJoinDist = 0.03;  // 肢体根首尾相接：一根的骨头与另一根子树里某骨的骨头距离 < 0.03 H
constexpr uint32_t kHandFan = 4;             // 掌 / 脚至少 4 个指 / 趾扇出子骨
constexpr uint32_t kHandDigitMaxBones = 5;   // 单根指 / 趾子树活骨数上限（含掌骨 + 3 指节 + 末节）
constexpr double   kHandDigitStepMax = 0.12; // 指 / 趾根骨头距掌 / 脚骨头距离上限（H 比例；膝/肘/腕/踝均 >= 0.13~0.26 H）
constexpr double   kHandDigitReachMax = 0.18;// 指 / 趾子树最远活骨头距掌 / 脚骨头距离上限（H 比例）
constexpr double   kHandFanBalance = 0.50;   // 扇出均衡度：第 4 长指 / 趾跨度 >= 最长指 / 趾跨度的 50%
constexpr double kRootHostReach = 0.12;  // 独立的根：到最近 BODY_MAJOR 骨 < 0.12 H 才可能是附属
constexpr double kNeckYLo = 0.70, kNeckYHi = 0.90, kNeckMid = 0.01;  // 颈部中线单骨辅助骨
constexpr double kJawBelow = 0.005;       // 头的子骨头位置 < 头骨头位置 + 0.005 H = 下颌类（头关节以下）
// ---- 预设几何分类（均为 H 的比例）
constexpr double kSkirtYLo = 0.35, kSkirtYHi = 0.68;  // 裙摆根高度带（A2）
constexpr uint32_t kSkirtMinChains = 4;               // 裙环最少链数（A2）
constexpr double kSkirtArc = 2.0943951023931957;      // 环绕体轴张角下限 120°（A2）
constexpr double kSkirtDrop = 0.02;                   // 朝下：末端比根低 >= 0.02 H
constexpr double kBustYLo = 0.70, kBustYHi = 0.85;    // 胸：根高度带（A2 为 0.65~0.82；下限 0.62 -> 0.70，排除腰部外套前片）
constexpr uint32_t kBustMaxNodes = 3;                 // 胸：1~2 节骨（<= 3 个节点）
constexpr double kBustMaxLen = 0.10;                  // 胸：总长 < 0.10 H（A2）
constexpr double kBustDxLo = 0.01, kBustDxHi = 0.12;  // 胸：偏离中面范围
constexpr double kMirrorTol = 0.03;                   // 左右成对：镜像位置误差 < 0.03 H
constexpr double kBustFront = 0.01;                   // 胸：质心在体轴前方 > 0.01 H（有前向时）
constexpr double kBustDroop = 0.7;                    // 胸：净垂落 / 链长 > 0.7（根→末朝下超过约 44°）为下垂衣片，不判胸
constexpr double kHeadZone = 0.75;                    // 头颈区：根高度 > 0.75 H（A2）
constexpr uint32_t kHeadHairNodes = 3;                // 头颈区：节数 >= 3
constexpr double kHeadHairLen = 0.08;                 // 头颈区：或总长 > 0.08 H（A2）
constexpr double kPonyYLo = 0.88, kPonyLen = 0.22;    // 马尾：高挂（> 0.88 H）、成对、总长 > 0.22 H
constexpr uint32_t kLongNodes = 6;                    // 躯干 / 肩部柔性长条：节数 >= 6（A2）
constexpr uint32_t kLongNodes2 = 4;                   //   或节数 >= 4 且总长 > 0.22 H（A2）
constexpr double kLongLen = 0.22;
constexpr double kAccLongLen = 0.35;                  // 名字命中饰品：节数 >= 4 且总长 > 0.35 m（节数 >= 6 同上）升级为长发
constexpr double kShortHairLen = 0.10;                // 名字命中泛指 hair：总长 < 0.10 H = 短发（刘海 / 鬓发）
constexpr uint32_t kPony1Nodes = 5;                   // 单条居中马尾：节数 >= 5
constexpr double kPony1Len = 0.20;                    //   总长 > 0.20 H
constexpr double kPonyBand = 0.05;                    //   同高度带 |dy| < 0.05 H 内没有别的独立发根
constexpr double kPonyCluster = 0.02;                 //   共点簇：发根距 < 2 cm（米）算同一簇
constexpr double kPonyNear = 0.025;                   // 同侧共根马尾附属发束距离阈值（~4.2 cm）
constexpr double kHairCurtainGap = 0.032;             // 跨中线连续后发帘的相邻发根连通距离上限（~5.3 cm，区分后发帘与左右独立双马尾）
constexpr double kBangsYLo = 0.80;                    // 头区短发相邻聚类最低相对高度
constexpr double kBangsDrop = 0.01;                   // 头区短发须朝下垂落
constexpr double kBangsNear = 0.05;                   // 头区短发相邻发束距离阈值（~8.2 cm）

double dist3(const float* a, const float* b) {
    double s = 0;
    for (int k = 0; k < 3; ++k) {
        const double d = static_cast<double>(a[k]) - b[k];
        s += d * d;
    }
    return std::sqrt(s);
}

}  // namespace

bool classify_skeleton(const Skeleton& sk, const SkinData& skin, const RuleSet& rules, const double up_in[3], BoneClassification& bc, BodyFrame& fr) {
    bc.clear();
    fr.clear();
    const size_t n = sk.bones.size();
    const uint32_t V = skin.vertex_count;
    if (!skin.valid || V == 0 || n == 0 || skin.pos_auth.size() < static_cast<size_t>(V) * 3u) return false;
    const bool csr = skin.weight_offsets.size() == static_cast<size_t>(V) + 1u && !skin.weight_bones.empty();
    if (!csr && skin.primary_bone.size() != V) return false;

    // ---- 蒙皮统计：每骨有效顶点数 / 权重和 / 加权质心
    std::vector<uint32_t> own(n, 0);
    std::vector<double> wsum(n, 0.0), cw(n, 0.0), cacc(n * 3u, 0.0);
    std::vector<uint8_t> vok(V, 0);  // 有蒙皮的顶点
    uint32_t vcount = 0;
    auto entries = [&](uint32_t v, auto&& fn) {
        if (csr) {
            for (uint32_t k = skin.weight_offsets[v]; k < skin.weight_offsets[v + 1] && k < skin.weights.size(); ++k) {
                const double w = skin.weights[k];
                const uint32_t b = skin.weight_bones[k];
                if (b < n && std::isfinite(w) && w > 0.0) fn(b, w);
            }
        } else if (skin.primary_bone[v] < n) {
            fn(skin.primary_bone[v], 1.0);
        }
    };
    for (uint32_t v = 0; v < V; ++v) {
        double tw = 0;
        entries(v, [&](uint32_t, double w) { tw += w; });
        if (tw <= 0) continue;
        ++vcount;
        vok[v] = 1;
        const float* p = &skin.pos_auth[static_cast<size_t>(v) * 3u];
        entries(v, [&](uint32_t b, double w) {
            const double nw = w / tw;
            wsum[b] += nw;
            if (nw > kVertWeight) {
                ++own[b];
                cw[b] += nw;
                for (int k = 0; k < 3; ++k) cacc[b * 3u + static_cast<size_t>(k)] += nw * p[k];
            }
        });
    }
    if (vcount < kDeadVerts) return false;

    // ---- 子树统计（与朝向无关的部分）
    std::vector<uint64_t> sub_cnt(own.begin(), own.end());
    std::vector<double> sub_w(n);
    for (size_t b = 0; b < n; ++b) sub_w[b] = wsum[b] / vcount;
    for (size_t k = sk.topo.size(); k-- > 0;) {
        const uint32_t b = sk.topo[k];
        const int32_t p = sk.bones[b].parent;
        if (p < 0) continue;
        sub_cnt[static_cast<size_t>(p)] += sub_cnt[b];
        sub_w[static_cast<size_t>(p)] += sub_w[b];
    }
    auto parent_of = [&](size_t b) { return sk.bones[b].parent; };
    auto dead = [&](size_t b) { return sub_cnt[b] < kDeadVerts; };
    // 骨架模式（蒙皮只覆盖身体一部分，如只有头 / 头发的模块，肢体子树全是无蒙皮的死枝）：厚度改用子树骨数
    bool skm = false;
    std::vector<uint32_t> sub_nb(n, 1);
    for (size_t k = sk.topo.size(); k-- > 0;) {
        const uint32_t b = sk.topo[k];
        if (sk.bones[b].parent >= 0) sub_nb[static_cast<size_t>(sk.bones[b].parent)] += sub_nb[b];
    }
    auto thick = [&](size_t b) { return skm ? sub_nb[b] >= kSkelLimbBones : (!dead(b) && sub_w[b] >= kThick); };

    double up[3] = {0, 1, 0};  // 权威空间向上轴（缺省 +Y）
    if (up_in) {
        double l = std::sqrt(up_in[0] * up_in[0] + up_in[1] * up_in[1] + up_in[2] * up_in[2]);
        if (l > 1e-12 && std::isfinite(l))
            for (int k = 0; k < 3; ++k) up[k] = up_in[k] / l;
    }
    // ---- 体型坐标系 ：向上轴 up 由宿主给定（miyura_rig_set_world_up，权威空间，单位向量）；
    // 横向轴依次试与向上最垂直的两根权威轴（去掉向上分量后归一），第一个能识别出“头 + 双腿”的即体型坐标系。
    // 之后一律在体型坐标系里算：x = 横向 E[0]·p，y = 向上 E[1]·p，z = 前后 E[2]·p（E[2] = E[0] × E[1]）。
    int ord[3] = {0, 1, 2};
    std::stable_sort(ord, ord + 3, [&](int a, int b) { return std::fabs(up[a]) < std::fabs(up[b]); });
    double E[3][3];
    auto canon_of = [&](const double* p, int k) { return E[k][0] * p[0] + E[k][1] * p[1] + E[k][2] * p[2]; };
    double H = 0, ymin = 0, xmid = 0, zmid = 0;
    std::vector<std::array<float, 3>> hd(n);
    std::vector<double> sub_miny(n), sub_xmin(n), sub_xmax(n);
    int32_t head = -1, leg[2] = {-1, -1}, arm[2] = {-1, -1};  // 每侧权重最大的最上层候选；下标 0 = +x 侧，1 = -x 侧
    std::vector<uint8_t> anc_head(n, 0), under_head(n, 0);  // under_head：头的子孙（头发 / 面部骨）不会是肢体
    auto ry = [&](size_t b) { return (static_cast<double>(hd[b][1]) - ymin) / H; };
    // 肢体子树必须基本落在本侧（side = +1：x > x_mid；-1：x < x_mid）
    auto one_sided = [&](size_t b, int side) {
        return side > 0 ? sub_xmin[b] >= xmid - kSideTol * H : sub_xmax[b] <= xmid + kSideTol * H;
    };
    std::vector<int32_t> leg_roots, arm_roots;  // 每侧权重最大的最上层候选，加上与之首尾相接的其他候选（手 / 脚常是独立的根）
    auto pick_top = [&](const std::vector<uint8_t>& cand, std::vector<int32_t>& roots) {
        std::vector<int32_t> tops;
        int32_t best = -1;
        auto wgt = [&](size_t b) { return skm ? static_cast<double>(sub_nb[b]) : sub_w[b]; };
        for (size_t b = 0; b < n; ++b) {
            if (!cand[b]) continue;
            const int32_t p = parent_of(b);
            if (p >= 0 && cand[static_cast<size_t>(p)]) continue;  // 只取最上层
            tops.push_back(static_cast<int32_t>(b));
            if (best < 0 || wgt(b) > wgt(static_cast<size_t>(best))) best = static_cast<int32_t>(b);
        }
        if (best < 0) return best;
        auto members = [&](int32_t r) {
            std::vector<uint32_t> out, st{static_cast<uint32_t>(r)};
            while (!st.empty()) {
                const uint32_t b = st.back();
                st.pop_back();
                out.push_back(b);
                for (uint32_t k : sk.children[b]) st.push_back(k);
            }
            return out;
        };
        std::vector<int32_t> joined{best};
        std::vector<std::vector<uint32_t>> mem{members(best)};
        bool grow = true;
        while (grow) {
            grow = false;
            for (int32_t t : tops) {
                if (std::find(joined.begin(), joined.end(), t) != joined.end()) continue;
                const std::vector<uint32_t> mt = members(t);
                bool touch = false;
                for (size_t j = 0; j < joined.size() && !touch; ++j) {
                    for (uint32_t u : mem[j])  // 只在叶端首尾相接（前臂末端 = 手根部）
                        if (sk.children[u].empty() && dist3(hd[u].data(), hd[static_cast<size_t>(t)].data()) < kJoinDist * H) { touch = true; break; }
                    for (uint32_t u : mt) {
                        if (touch) break;
                        if (sk.children[u].empty() && dist3(hd[u].data(), hd[static_cast<size_t>(joined[j])].data()) < kJoinDist * H) touch = true;
                    }
                }
                if (touch) {
                    joined.push_back(t);
                    mem.push_back(mt);
                    grow = true;
                }
            }
        }
        for (int32_t r : joined) roots.push_back(r);
        return best;
    };
    auto analyze = [&](int li, bool skm_) -> bool {
        skm = skm_;
        {  // 本次假设的体型基：E[1] = up，E[0] = 第 li 根最垂直轴去掉向上分量，E[2] = E[0] × E[1]
            const int ax = ord[li];
            double d = up[ax], l2 = 0;
            for (int k = 0; k < 3; ++k) {
                E[0][k] = (k == ax ? 1.0 : 0.0) - d * up[k];
                E[1][k] = up[k];
                l2 += E[0][k] * E[0][k];
            }
            for (int k = 0; k < 3; ++k) E[0][k] /= std::sqrt(l2);
            for (int k = 0; k < 3; ++k) E[2][k] = E[0][(k + 1) % 3] * E[1][(k + 2) % 3] - E[0][(k + 2) % 3] * E[1][(k + 1) % 3];
        }
        double L[3] = {1e30, 1e30, 1e30}, U[3] = {-1e30, -1e30, -1e30};
        std::vector<double> xs;  // 横向坐标：体中面取中位数（一侧臂伸出 / 不对称姿势时包围盒中点会偏）
        auto grow = [&](const double* p) {
            for (int k = 0; k < 3; ++k) {
                const double c = canon_of(p, k);
                L[k] = std::min(L[k], c);
                U[k] = std::max(U[k], c);
            }
            xs.push_back(canon_of(p, 0));
        };
        if (skm) {
            for (const Bone& b : sk.bones) grow(std::array<double, 3>{b.head[0], b.head[1], b.head[2]}.data());
        } else {
            for (uint32_t v = 0; v < V; ++v)
                if (vok[v]) grow(std::array<double, 3>{skin.pos_auth[v * 3u], skin.pos_auth[v * 3u + 1], skin.pos_auth[v * 3u + 2]}.data());
        }
        H = U[1] - L[1];
        if (H < 1e-3) return false;
        ymin = L[1];
        std::nth_element(xs.begin(), xs.begin() + static_cast<std::ptrdiff_t>(xs.size() / 2), xs.end());
        xmid = xs[xs.size() / 2];
        zmid = 0.5 * (L[2] + U[2]);
        for (size_t b = 0; b < n; ++b) {
            const double h[3] = {sk.bones[b].head[0], sk.bones[b].head[1], sk.bones[b].head[2]};
            for (int k = 0; k < 3; ++k) hd[b][static_cast<size_t>(k)] = static_cast<float>(canon_of(h, k));
            sub_miny[b] = hd[b][1];
            sub_xmin[b] = sub_xmax[b] = hd[b][0];
        }
        for (size_t k = sk.topo.size(); k-- > 0;) {
            const uint32_t b = sk.topo[k];
            const int32_t p = parent_of(b);
            if (p < 0) continue;
            const size_t q = static_cast<size_t>(p);
            sub_miny[q] = std::min(sub_miny[q], sub_miny[b]);
            sub_xmin[q] = std::min(sub_xmin[q], sub_xmin[b]);
            sub_xmax[q] = std::max(sub_xmax[q], sub_xmax[b]);
        }
        // 头：厚、中面、头高度带内的骨里，自身蒙皮顶点数不小于最大者 1/4 的骨中，蒙皮质心最高者
        // （发束 / 长发的根也可能很厚，但它们自身蒙皮少且质心低）
        head = -1;
        leg[0] = leg[1] = arm[0] = arm[1] = -1;
        leg_roots.clear();
        std::vector<size_t> cands;
        uint32_t max_own = 0;
        for (size_t b = 0; b < n; ++b) {
            if (!thick(b) || own[b] < kDeadVerts) continue;
            const double r = ry(b);
            if (std::fabs(hd[b][0] - xmid) >= kMidBand * H || r < kHeadYLo || r > kHeadYHi) continue;
            cands.push_back(b);
            max_own = std::max(max_own, own[b]);
        }
        double best_cy = -1e30;
        for (size_t b : cands) {
            if (own[b] * kHeadOwnDiv < max_own) continue;
            const double cy = own[b] >= kDeadVerts ? canon_of(&cacc[b * 3u], 1) / cw[b] : hd[b][1];
            if (cy > best_cy) {
                best_cy = cy;
                head = static_cast<int32_t>(b);
            }
        }
        std::fill(anc_head.begin(), anc_head.end(), uint8_t{0});
        for (int32_t x = head; x >= 0; x = parent_of(static_cast<size_t>(x))) anc_head[static_cast<size_t>(x)] = 1;
        if (head < 0) return false;
        std::fill(under_head.begin(), under_head.end(), uint8_t{0});
        for (std::vector<uint32_t> st{static_cast<uint32_t>(head)}; !st.empty();) {
            const uint32_t b = st.back();
            st.pop_back();
            under_head[b] = 1;
            for (uint32_t k : sk.children[b]) st.push_back(k);
        }
        // 腿：厚、非头祖先、腿根高度带、偏离中面、子树落地且在本侧；每侧取最上层中权重最大者；双腿高度镜像
        for (int s = 0; s < 2; ++s) {
            const int side = s == 0 ? 1 : -1;
            std::vector<uint8_t> cand(n, 0);
            for (size_t b = 0; b < n; ++b) {
                if (!thick(b) || anc_head[b] || under_head[b]) continue;
                const double r = ry(b), dx = (static_cast<double>(hd[b][0]) - xmid) * side / H;
                if (r < kLegYLo || r > kLegYHi || dx < kLegDxLo || dx > kLegDxHi) continue;
                if ((sub_miny[b] - ymin) / H >= kLegFoot || !one_sided(b, side)) continue;
                cand[b] = 1;
            }
            leg[s] = pick_top(cand, leg_roots);
        }
        if (leg[0] < 0 || leg[1] < 0 || std::fabs(ry(static_cast<size_t>(leg[0])) - ry(static_cast<size_t>(leg[1]))) > kLegMirrorY) {
            leg[0] = leg[1] = -1;
            return false;
        }
        // 双腿蒙皮质心必须明显低于头的蒙皮质心（排除头发 / 披风的厚发束与错误朝向假设）
        std::vector<double> scw(n), scy(n);
        for (size_t b = 0; b < n; ++b) {
            scw[b] = skm ? 1.0 : cw[b];
            scy[b] = skm ? hd[b][1] : canon_of(&cacc[b * 3u], 1);
        }
        for (size_t k = sk.topo.size(); k-- > 0;) {
            const uint32_t b = sk.topo[k];
            const int32_t p = parent_of(b);
            if (p < 0) continue;
            scw[static_cast<size_t>(p)] += scw[b];
            scy[static_cast<size_t>(p)] += scy[b];
        }
        const double head_cy = !skm && own[static_cast<size_t>(head)] >= kDeadVerts ? canon_of(&cacc[static_cast<size_t>(head) * 3u], 1) / cw[static_cast<size_t>(head)] : hd[static_cast<size_t>(head)][1];
        for (int s = 0; s < 2; ++s) {
            const size_t l = static_cast<size_t>(leg[s]);
            if (scw[l] <= 0 || head_cy - scy[l] / scw[l] < kLegBelowHead * H) {
                leg[0] = leg[1] = -1;
                return false;
            }
        }
        // 臂：厚、非头祖先 / 子孙、非腿、臂根高度带、子树落在本侧且横向伸出；每侧至少一条，两侧都要有
        std::vector<uint8_t> in_leg(n, 0);
        for (int32_t r : leg_roots)
            for (std::vector<uint32_t> st{static_cast<uint32_t>(r)}; !st.empty();) {
                const uint32_t b = st.back();
                st.pop_back();
                in_leg[b] = 1;
                for (uint32_t k : sk.children[b]) st.push_back(k);
            }
        arm_roots.clear();
        for (int s = 0; s < 2; ++s) {
            const int side = s == 0 ? 1 : -1;
            std::vector<uint8_t> cand(n, 0);
            for (size_t b = 0; b < n; ++b) {
                if (!(skm ? thick(b) : !dead(b) && sub_w[b] >= kArmThick) || anc_head[b] || under_head[b] || in_leg[b]) continue;
                const double r = ry(b);
                if (r < kArmYLo || r > kArmYHi || !one_sided(b, side)) continue;
                const double reach = std::max(std::fabs(sub_xmin[b] - xmid), std::fabs(sub_xmax[b] - xmid)) / H;
                if (reach <= kArmReach) continue;
                cand[b] = 1;
            }
            arm[s] = pick_top(cand, arm_roots);
        }
        if (arm[0] < 0 && arm[1] < 0) return false;  // 单侧臂也算（摆拍静止帧可不对称），但至少要有一条
        return true;
    };
    bool human = false;
    for (int mode = 0; mode < 2 && !human; ++mode)  // 先按蒙皮包围盒识别；不行再按骨架整体范围识别（部分身体的模块）
        for (int li = 0; li < 2 && !human; ++li) human = analyze(li, mode == 1);
    if (!human) {  // 未识别出人形：用第一个横向假设、蒙皮包围盒给出体型参数
        analyze(0, false);
        if (H < 1e-3) return false;
    }

    fr.valid = true;
    for (int k = 0; k < 3; ++k)
        for (int j = 0; j < 3; ++j) (k == 0 ? fr.ex : k == 1 ? fr.ey : fr.ez)[j] = E[k][j];
    fr.ymin = ymin;
    fr.H = H;
    fr.xmid = xmid;
    fr.own = own;
    fr.cen.assign(n * 3u, 0.0f);
    for (size_t b = 0; b < n; ++b) {
        if (own[b] >= kDeadVerts) {
            for (int k = 0; k < 3; ++k) fr.cen[b * 3u + static_cast<size_t>(k)] = static_cast<float>(canon_of(&cacc[b * 3u], k) / cw[b]);
        } else {
            for (size_t k = 0; k < 3; ++k) fr.cen[b * 3u + k] = hd[b][k];
        }
    }
    std::vector<uint8_t> in_limb(n, 0), major(n, 0);
    auto mark_subtree = [&](int32_t root, std::vector<uint8_t>& flag) {
        std::vector<uint32_t> st{static_cast<uint32_t>(root)};
        while (!st.empty()) {
            const uint32_t b = st.back();
            st.pop_back();
            flag[b] = 1;
            for (uint32_t c : sk.children[b]) st.push_back(c);
        }
    };
    if (human) {
        for (int32_t r : leg_roots) mark_subtree(r, in_limb);
        for (int32_t r : arm_roots) mark_subtree(r, in_limb);
        // BODY_MAJOR：头及祖先、肢体根及祖先、肢体内的厚骨
        for (int32_t a = head; a >= 0; a = parent_of(static_cast<size_t>(a))) major[static_cast<size_t>(a)] = 1;
        for (const std::vector<int32_t>* roots : {&leg_roots, &arm_roots})
            for (int32_t r : *roots)
                for (int32_t a = r; a >= 0; a = parent_of(static_cast<size_t>(a))) major[static_cast<size_t>(a)] = 1;
        for (size_t b = 0; b < n; ++b)
            if (in_limb[b] && !dead(b) && sub_w[b] >= kThick) major[b] = 1;  // 肢体内按蒙皮权重厚的骨（骨架模式的子树骨数判据不用于此）
        // 肢体主干：从每个肢体根一路走向子树里离根最远的子骨（上臂 / 前臂 / 手、大腿 / 小腿 / 脚的蒙皮常被扭转骨分走，单看厚度会断）
        for (const std::vector<int32_t>* roots : {&leg_roots, &arm_roots})
            for (int32_t r : *roots) {
                auto far_of = [&](uint32_t c0) {
                    double d = 0;
                    std::vector<uint32_t> st{c0};
                    while (!st.empty()) {
                        const uint32_t s = st.back();
                        st.pop_back();
                        d = std::max(d, dist3(hd[s].data(), hd[static_cast<size_t>(r)].data()));
                        for (uint32_t k : sk.children[s]) st.push_back(k);
                    }
                    return d;
                };
                for (int32_t b = r; b >= 0;) {
                    major[static_cast<size_t>(b)] = 1;
                    int32_t best_cont = -1, best_any = -1;
                    double bd_cont = -1.0, bd_any = -1.0;
                    bool has_cont = false;
                    std::vector<double> digit_exts;
                    for (uint32_t ch : sk.children[static_cast<size_t>(b)]) {
                        if (dead(ch)) continue;
                        const double far_d = far_of(ch);
                        const double step_d = dist3(hd[ch].data(), hd[static_cast<size_t>(b)].data());
                        double ext_b = 0.0;
                        uint32_t live_nb = 0;
                        {
                            std::vector<uint32_t> stk{ch};
                            while (!stk.empty()) {
                                const uint32_t s = stk.back();
                                stk.pop_back();
                                if (dead(s)) continue;
                                ++live_nb;
                                ext_b = std::max(ext_b, dist3(hd[s].data(), hd[static_cast<size_t>(b)].data()));
                                for (uint32_t k : sk.children[s]) stk.push_back(k);
                            }
                        }
                        const bool is_thick = !skm && sub_w[ch] >= kThick;
                        const bool is_rule_sec = match_rules(rules, normalize_name(sk.bones[ch].name)).matched;
                        const bool is_digit = !is_rule_sec && !is_thick && live_nb <= kHandDigitMaxBones &&
                                              step_d < kHandDigitStepMax * H && ext_b < kHandDigitReachMax * H;
                        const bool is_cont = !is_rule_sec && (is_thick || step_d >= kHandDigitStepMax * H);
                        if (is_digit) digit_exts.push_back(ext_b);
                        if (is_cont) {
                            has_cont = true;
                            if (far_d > bd_cont + 1e-9) {
                                bd_cont = far_d;
                                best_cont = static_cast<int32_t>(ch);
                            }
                        }
                        if (!is_rule_sec && far_d > bd_any + 1e-9) {
                            bd_any = far_d;
                            best_any = static_cast<int32_t>(ch);
                        }
                    }
                    std::sort(digit_exts.begin(), digit_exts.end(), [](double x, double y) { return x > y; });
                    const bool is_hand_fan = !has_cont && digit_exts.size() >= kHandFan && digit_exts[0] > 1e-9 &&
                                             digit_exts[kHandFan - 1] >= kHandFanBalance * digit_exts[0];
                    b = is_hand_fan ? -1 : (best_cont >= 0 ? best_cont : best_any);
                }
            }
    }

    bc.cls.assign(n, BONE_CLASS_UNKNOWN);
    bc.body_host.assign(n, -1);
    fr.human = human;

    if (!human) {
        // 未识别出人形：静态道具默认不拆；有动画标志（模型里有被驱动的骨）或命中通用物理命名提示时才放行
        bool any_anim = false;
        for (const Bone& b : sk.bones)
            if (b.flags & MIYURA_RIG_BONE_HAS_ANIMATION) any_anim = true;
        std::vector<uint8_t> hint(n, 0);
        for (uint32_t b : sk.topo) {
            const int32_t p = parent_of(b);
            hint[b] = (p >= 0 && hint[static_cast<size_t>(p)]) || match_rules(rules, normalize_name(sk.bones[b].name)).matched;
        }
        for (size_t b = 0; b < n; ++b)
            bc.cls[b] = (hint[b] || (!dead(b) && any_anim)) ? BONE_CLASS_SECONDARY : BONE_CLASS_NONPHYSICAL;
        bc.valid = true;
        return true;
    }

    // ---- 人形：逐骨分类（父骨在前）
    auto subtree_of = [&](size_t root, std::vector<uint32_t>& out) {
        out.clear();
        std::vector<uint32_t> st{static_cast<uint32_t>(root)};
        while (!st.empty()) {
            const uint32_t b = st.back();
            st.pop_back();
            out.push_back(b);
            for (uint32_t c : sk.children[b]) st.push_back(c);
        }
    };
    // 每骨有效顶点列表（CSR，首次需要点云时才建）
    std::vector<uint32_t> vstart, vlist;
    auto build_vlists = [&]() {
        vstart.assign(n + 1, 0);
        for (int pass = 0; pass < 2; ++pass) {
            std::vector<uint32_t> fill(vstart.begin(), vstart.end() - 1);
            for (uint32_t v = 0; v < V; ++v)
                entries(v, [&](uint32_t b, double w) {
                    if (w <= kVertWeight) return;
                    if (pass == 0) ++vstart[b + 1];
                    else vlist[fill[b]++] = v;
                });
            if (pass == 0) {
                for (size_t b = 0; b < n; ++b) vstart[b + 1] += vstart[b];
                vlist.assign(vstart[n], 0);
            }
        }
    };
    // 子树蒙皮顶点上 BODY_MAJOR 骨所占权重的平均值
    std::vector<uint32_t> stamp(V, 0);
    uint32_t stamp_v = 0;
    auto bodyfrac = [&](const std::vector<uint32_t>& bones) {
        if (vstart.empty()) build_vlists();
        ++stamp_v;
        double acc = 0;
        uint32_t cnt = 0;
        for (uint32_t b : bones)
            for (uint32_t k = vstart[b]; k < vstart[b + 1]; ++k) {
                const uint32_t v = vlist[k];
                if (stamp[v] == stamp_v) continue;
                stamp[v] = stamp_v;
                double tw = 0, mw = 0;
                entries(v, [&](uint32_t e, double w) {
                    tw += w;
                    if (major[e]) mw += w;
                });
                if (tw > 0) {
                    acc += mw / tw;
                    ++cnt;
                }
            }
        return cnt ? acc / cnt : 0.0;
    };
    // 末梢自由度判据：子树末梢（叶）骨的主导顶点（归一权重 > kTipDom；叶骨没有时取子树内全部骨）的“空间嵌入度”：
    // 顶点周围 kEmbedR * H 内的其他顶点里，不属于本子树（主导骨不在子树内）者的占比。眼睑 / 眉 / 睫毛等表情骨成簇嵌在脸部网格里 -> 高；
    // 耳环 / 小吊坠是脱离身体主壳的自由端，周围基本是自己的网格 -> 低。无末梢顶点返回 -1。
    // （实测末梢顶点的身体伴随权重在表情骨与胸 / 头发上同分布，不能区分，故不用；见报告。）
    std::vector<uint32_t> vdom;  // 每顶点主导骨（首次需要时建）
    std::vector<std::pair<uint64_t, uint32_t>> grid;  // (体素键, 顶点) 升序：确定性的空间索引
    std::vector<uint8_t> insub(n, 0);
    const double cell = kEmbedR * H;
    auto cell_of = [&](const float* q, int64_t c[3]) {
        for (int k = 0; k < 3; ++k) c[k] = static_cast<int64_t>(std::floor(static_cast<double>(q[k]) / cell));
    };
    auto cell_key = [](int64_t x, int64_t y, int64_t z) {
        return (static_cast<uint64_t>(x + (1 << 20)) << 42) ^ (static_cast<uint64_t>(y + (1 << 20)) << 21) ^ static_cast<uint64_t>(z + (1 << 20));
    };
    auto tip_embed = [&](const std::vector<uint32_t>& bones) {
        double out = -1;
        if (vstart.empty()) build_vlists();
        if (vdom.empty()) {
            vdom.assign(V, static_cast<uint32_t>(n));
            for (uint32_t v = 0; v < V; ++v) {
                double best = 0;
                entries(v, [&](uint32_t e, double w) {
                    if (w > best) {
                        best = w;
                        vdom[v] = e;
                    }
                });
                if (vok[v]) {
                    int64_t c[3];
                    cell_of(&skin.pos_auth[static_cast<size_t>(v) * 3u], c);
                    grid.emplace_back(cell_key(c[0], c[1], c[2]), v);
                }
            }
            std::sort(grid.begin(), grid.end());
        }
        std::vector<uint32_t> tips;
        for (uint32_t b : bones) insub[b] = 1;
        for (int pass = 0; pass < 2 && tips.empty(); ++pass) {  // 先取末梢（叶）骨；叶骨没有主导顶点时退而取子树内所有骨
            ++stamp_v;
            for (uint32_t b : bones) {
                if (pass == 0 && !sk.children[b].empty()) continue;
                for (uint32_t k = vstart[b]; k < vstart[b + 1]; ++k) {
                    const uint32_t v = vlist[k];
                    if (stamp[v] == stamp_v) continue;
                    stamp[v] = stamp_v;
                    double tw = 0, wb = 0;
                    entries(v, [&](uint32_t e, double w) {
                        tw += w;
                        if (e == b) wb += w;
                    });
                    if (tw <= 0 || wb / tw <= kTipDom) continue;
                    tips.push_back(v);
                }
            }
        }
        if (!tips.empty()) {
            const size_t step = (tips.size() + kEmbedSamples - 1) / kEmbedSamples;  // 最多均匀抽样 kEmbedSamples 个末梢顶点
            double acc = 0;
            uint32_t cnt = 0;
            for (size_t i = 0; i < tips.size(); i += step) {
                const float* q = &skin.pos_auth[static_cast<size_t>(tips[i]) * 3u];
                int64_t c[3];
                cell_of(q, c);
                uint32_t nall = 0, nout = 0;
                for (int64_t dx = -1; dx <= 1; ++dx)
                    for (int64_t dy = -1; dy <= 1; ++dy)
                        for (int64_t dz = -1; dz <= 1; ++dz) {
                            const uint64_t key = cell_key(c[0] + dx, c[1] + dy, c[2] + dz);
                            for (auto it = std::lower_bound(grid.begin(), grid.end(), std::make_pair(key, uint32_t{0})); it != grid.end() && it->first == key; ++it) {
                                if (it->second == tips[i] || dist3(&skin.pos_auth[static_cast<size_t>(it->second) * 3u], q) >= cell) continue;
                                ++nall;
                                nout += vdom[it->second] >= n || !insub[vdom[it->second]];
                            }
                        }
                acc += nall ? static_cast<double>(nout) / nall : 0.0;
                ++cnt;
            }
            out = acc / cnt;
        }
        for (uint32_t b : bones) insub[b] = 0;
        return out;
    };
    // 子树蒙皮点云（顶点权重 > kVertWeight）到 at 骨头的 90 分位距离，以身高为单位；点太少返回 1e9
    auto reach90 = [&](const std::vector<uint32_t>& bones, size_t at) {
        if (vstart.empty()) build_vlists();
        std::vector<double> d;
        for (uint32_t b : bones)
            for (uint32_t k = vstart[b]; k < vstart[b + 1]; ++k) d.push_back(dist3(&skin.pos_auth[static_cast<size_t>(vlist[k]) * 3u], sk.bones[at].head));
        if (d.size() < kDeadVerts) return 1e9;
        std::sort(d.begin(), d.end());
        return d[static_cast<size_t>(0.9 * static_cast<double>(d.size() - 1))] / H;
    };
    // 小子树贴身判据：根骨头与某 BODY_MAJOR 骨的骨头重合，或所有骨头都贴着某段 BODY_MAJOR 父子骨连线
    std::vector<std::pair<uint32_t, uint32_t>> segs;
    for (size_t m = 0; m < n; ++m)
        if (major[m] && own[m] >= kDeadVerts)
            for (uint32_t ch : sk.children[m])
                if (major[ch] && own[ch] >= kDeadVerts) segs.emplace_back(static_cast<uint32_t>(m), ch);
    auto seg_dist = [&](const float* p, uint32_t a, uint32_t bb) {
        double ab[3], ap[3], l2 = 0, t = 0;
        for (int k = 0; k < 3; ++k) {
            ab[k] = static_cast<double>(hd[bb][static_cast<size_t>(k)]) - hd[a][static_cast<size_t>(k)];
            ap[k] = static_cast<double>(p[k]) - hd[a][static_cast<size_t>(k)];
            l2 += ab[k] * ab[k];
            t += ab[k] * ap[k];
        }
        t = l2 > 1e-12 ? std::min(1.0, std::max(0.0, t / l2)) : 0.0;
        double d2 = 0;
        for (int k = 0; k < 3; ++k) {
            const double e = ap[k] - t * ab[k];
            d2 += e * e;
        }
        return std::sqrt(d2);
    };
    auto near_body = [&](const std::vector<uint32_t>& bones) {
        for (size_t m = 0; m < n; ++m)
            if (major[m] && own[m] >= kDeadVerts && dist3(hd[bones[0]].data(), hd[m].data()) < kJointDist * H) return true;
        for (uint32_t s : bones) {
            double best = 1e30;
            for (const auto& sg : segs) best = std::min(best, seg_dist(hd[s].data(), sg.first, sg.second));
            if (best >= kAxisDist * H) return false;
        }
        return !segs.empty();
    };
    // 头壳参考椭球严格内腔判定（仅 host == head，不依赖骨名，与顶点顺序无关）
    struct HeadEllipsoid {
        bool built = false, valid = false;
        double c[3] = {}, a[3] = {}, hy_lo = 0.0, hy_hi = 0.0;
    } head_shell;
    auto ensure_head_shell = [&]() {
        if (head_shell.built) return head_shell.valid;
        head_shell.built = true;
        if (head < 0) return false;
        if (vstart.empty()) build_vlists();
        const size_t hb = static_cast<size_t>(head);
        const uint32_t beg = vstart[hb], end = vstart[hb + 1];
        if (end - beg < kHeadShellMinVerts) return false;
        std::vector<double> hx, hy, hz;
        hx.reserve(end - beg);
        hy.reserve(end - beg);
        hz.reserve(end - beg);
        ++stamp_v;
        for (uint32_t k = beg; k < end; ++k) {
            const uint32_t v = vlist[k];
            if (stamp[v] == stamp_v) continue;
            stamp[v] = stamp_v;
            const float* pf = &skin.pos_auth[static_cast<size_t>(v) * 3u];
            const double pd[3] = {pf[0], pf[1], pf[2]};
            hx.push_back(canon_of(pd, 0));
            hy.push_back(canon_of(pd, 1));
            hz.push_back(canon_of(pd, 2));
        }
        const size_t m = hx.size();
        if (m < kHeadShellMinVerts) return false;
        std::sort(hx.begin(), hx.end());
        std::sort(hy.begin(), hy.end());
        std::sort(hz.begin(), hz.end());
        const size_t lo = static_cast<size_t>(std::floor(0.02 * static_cast<double>(m - 1)));
        const size_t hi = m - 1 - lo;
        const double l[3] = {hx[lo], hy[lo], hz[lo]};
        const double u[3] = {hx[hi], hy[hi], hz[hi]};
        for (int k = 0; k < 3; ++k) {
            head_shell.c[k] = 0.5 * (l[k] + u[k]);
            head_shell.a[k] = 0.5 * (u[k] - l[k]);
            if (!(head_shell.a[k] > kHeadShellMinAxis * H)) return false;
        }
        head_shell.hy_lo = l[1];
        head_shell.hy_hi = u[1];
        head_shell.valid = true;
        return true;
    };
    auto head_cavity_e = [&](const double p[3]) {
        const double dx = (p[0] - head_shell.c[0]) / head_shell.a[0];
        const double dy = (p[1] - head_shell.c[1]) / head_shell.a[1];
        const double dz = (p[2] - head_shell.c[2]) / head_shell.a[2];
        return ((dx * dx) + (dy * dy)) + (dz * dz);
    };
    auto in_head_cavity = [&](const std::vector<uint32_t>& bones, size_t root_b) -> bool {
        if (bones.size() > kHeadCavityMaxBones || !ensure_head_shell()) return false;
        const float* rh = sk.bones[root_b].head;
        const double y_lo = head_shell.hy_lo + kHeadCavityChinFrac * (head_shell.hy_hi - head_shell.hy_lo);
        const double y_hi = head_shell.c[1] + kHeadCavityTopFrac * head_shell.a[1];
        for (uint32_t s : bones) {
            const float* pts[2] = {sk.bones[s].head, sk.bones[s].tail};
            for (const float* pf : pts) {
                if (dist3(pf, rh) >= kHeadCavitySpan * H) return false;
                const double pd[3] = {pf[0], pf[1], pf[2]};
                const double pc[3] = {canon_of(pd, 0), canon_of(pd, 1), canon_of(pd, 2)};
                if (head_cavity_e(pc) > kHeadCavityBoneE) return false;
                if (pc[1] < y_lo || pc[1] > y_hi) return false;
            }
        }
        if (reach90(bones, root_b) >= kHeadCavityReach90) return false;
        if (vstart.empty()) build_vlists();
        std::vector<double> ev;
        ++stamp_v;
        for (uint32_t s : bones) {
            for (uint32_t k = vstart[s]; k < vstart[s + 1]; ++k) {
                const uint32_t v = vlist[k];
                if (stamp[v] == stamp_v) continue;
                stamp[v] = stamp_v;
                const float* pf = &skin.pos_auth[static_cast<size_t>(v) * 3u];
                const double pd[3] = {pf[0], pf[1], pf[2]};
                const double pc[3] = {canon_of(pd, 0), canon_of(pd, 1), canon_of(pd, 2)};
                ev.push_back(head_cavity_e(pc));
            }
        }
        if (ev.size() < kDeadVerts) return false;
        std::sort(ev.begin(), ev.end());
        return ev[static_cast<size_t>(0.9 * static_cast<double>(ev.size() - 1))] <= kHeadCavityVertE;
    };
    // 垂挂链：子树是一条 >= 2 节的线性链（无分叉），根骨头 -> 末骨骨尾朝下（余弦 >= kHangCos）。
    // 刘海 / 鬓发 / 耳坠按此判为垂挂物，不因“点云紧凑且嵌在相邻发束里”或“根在头关节以下”被当作面部骨（舌头等朝前的内腔骨不受影响）。
    auto hanging_chain = [&](const std::vector<uint32_t>& bones, uint32_t root_b) {
        if (bones.size() < 2) return false;
        uint32_t tip = root_b;
        for (size_t i = 1; i < bones.size(); ++i) {
            if (sk.children[tip].size() != 1) return false;
            tip = sk.children[tip][0];
        }
        if (!sk.children[tip].empty()) return false;
        const double tt[3] = {sk.bones[tip].tail[0], sk.bones[tip].tail[1], sk.bones[tip].tail[2]};
        double d[3], l2 = 0;
        for (int k = 0; k < 3; ++k) {
            d[k] = canon_of(tt, k) - hd[root_b][static_cast<size_t>(k)];
            l2 += d[k] * d[k];
        }
        return l2 > 0 && -d[1] >= kHangCos * std::sqrt(l2);
    };
    // 眼骨：单骨、顶点几乎全部刚性绑定在本骨上，点云贴着头壳（90 分位二次型 <= kEyeShellE）、质心在头壳前缘的水平外圈
    // 且不高于头壳中心，末梢嵌在周围网格里。骨尾不参与（VRoid 等叶骨骨尾常为导入时补的竖直默认值，会伸出头壳，使内腔判定失效）。
    // 耳环 / 耳钉 / 发饰同为刚性单骨，但嵌入度低或伸出头壳。
    auto eye_like = [&](uint32_t b) {
        if (!sk.children[b].empty() || !ensure_head_shell()) return false;
        if (vstart.empty()) build_vlists();
        double nv = 0, nr = 0, cc[3] = {0, 0, 0};
        std::vector<double> ev;
        ++stamp_v;
        for (uint32_t k = vstart[b]; k < vstart[b + 1]; ++k) {
            const uint32_t v = vlist[k];
            if (stamp[v] == stamp_v) continue;
            stamp[v] = stamp_v;
            double tw = 0, wb = 0;
            entries(v, [&](uint32_t e, double w) {
                tw += w;
                if (e == b) wb += w;
            });
            nv += 1;
            if (tw > 0 && wb / tw >= 0.999) nr += 1;
            const float* pf = &skin.pos_auth[static_cast<size_t>(v) * 3u];
            const double pd[3] = {pf[0], pf[1], pf[2]};
            const double pc[3] = {canon_of(pd, 0), canon_of(pd, 1), canon_of(pd, 2)};
            ev.push_back(head_cavity_e(pc));
            for (int q = 0; q < 3; ++q) cc[q] += pc[q];
        }
        if (ev.size() < kDeadVerts || nr < kEyeRigid * nv) return false;
        std::sort(ev.begin(), ev.end());
        if (ev[static_cast<size_t>(0.9 * static_cast<double>(ev.size() - 1))] > kEyeShellE) return false;
        for (int q = 0; q < 3; ++q) cc[q] = (cc[q] / static_cast<double>(ev.size()) - head_shell.c[q]) / head_shell.a[q];
        if (cc[1] > 0 || cc[0] * cc[0] + cc[2] * cc[2] < kEyeRadial * kEyeRadial) return false;
        const std::vector<uint32_t> one{b};
        return tip_embed(one) >= kEyeEmbed;
    };
    // 腿根裙摆豁免：挂在大腿根（leg_roots 本身，不含膝 / 小腿 / 脚）上的裙串不按肢体附属（in_limb）或贴体辅助骨
    // （near_body）判成 BODY_MINOR。门禁：①规则名（b 或其直接子骨命中预设为 "skirt" 的规则）或无名裙环兜底；
    // ②根高度带 ry(b) ∈ [kSkirtYLo, kSkirtYHi]；③下垂：head[b] 指向子树远端（>= 2 骨取最远子骨头，单骨取 tail[b]）的
    // 向量长 >= kSkirtDropLen·H 且与向下夹角余弦 >= kSkirtDropCos。无名兜底额外要求 >= 2 骨、bodyfrac < kHelperBodyFrac，
    // 且与躯干 / 腿根上其他同类下垂子树（>= kSkirtRingMin 条）水平方位覆盖 >= 180°。
    std::vector<uint8_t> is_leg_root(n, 0), arm_sub(n, 0);
    for (int32_t r : leg_roots) is_leg_root[static_cast<size_t>(r)] = 1;
    for (int32_t r : arm_roots) mark_subtree(r, arm_sub);
    auto drooping = [&](uint32_t b, const std::vector<uint32_t>& sb) {
        double tip[3];
        if (sb.size() >= 2) {
            double best = -1;
            for (uint32_t s : sb) {
                if (s == b) continue;
                const double d = dist3(hd[s].data(), hd[b].data());
                if (d > best) {
                    best = d;
                    for (int k = 0; k < 3; ++k) tip[k] = hd[s][static_cast<size_t>(k)];
                }
            }
        } else {
            const double t[3] = {sk.bones[b].tail[0], sk.bones[b].tail[1], sk.bones[b].tail[2]};
            for (int k = 0; k < 3; ++k) tip[k] = canon_of(t, k);
        }
        double d[3], l = 0;
        for (int k = 0; k < 3; ++k) {
            d[k] = tip[k] - hd[b][static_cast<size_t>(k)];
            l += d[k] * d[k];
        }
        l = std::sqrt(l);
        return l >= kSkirtDropLen * H && -d[1] / l >= kSkirtDropCos;
    };
    auto skirt_named = [&](uint32_t b) {
        auto is_skirt = [&](uint32_t x) {
            const RuleMatch m = match_rules(rules, normalize_name(sk.bones[x].name));
            return m.matched && rules.rules[static_cast<size_t>(m.rule_index)].preset == "skirt";
        };
        if (is_skirt(b)) return true;
        for (uint32_t c : sk.children[b])
            if (is_skirt(c)) return true;
        return false;
    };
    // 顶层非厚子树中满足位置 + 下垂 + 非皮肤辅助骨的“无名裙片”，宿主为腿根或躯干（不在臂内、不在头下）
    std::vector<uint8_t> ring_ok(n, 0);
    std::vector<uint32_t> sub_r;
    if (human) {
        std::vector<uint32_t> ring;
        std::vector<double> az;
        for (uint32_t b : sk.topo) {
            const int32_t p = parent_of(b);
            if (p < 0 || !major[static_cast<size_t>(p)] || major[b] || dead(b) || under_head[b] || arm_sub[b]) continue;
            const size_t q = static_cast<size_t>(p);
            if (in_limb[q] && !is_leg_root[q]) continue;
            const double r = ry(b);
            if (r < kSkirtYLo || r > kSkirtYHi) continue;
            subtree_of(b, sub_r);
            if (sub_r.size() < 2 || !drooping(b, sub_r) || bodyfrac(sub_r) >= kHelperBodyFrac) continue;
            ring.push_back(b);
            az.push_back(std::atan2(hd[b][2] - zmid, hd[b][0] - xmid));
        }
        if (ring.size() >= kSkirtRingMin) {
            std::vector<double> s = az;
            std::sort(s.begin(), s.end());
            double gap = s.front() + 2.0 * kPi - s.back();
            for (size_t k = 1; k < s.size(); ++k) gap = std::max(gap, s[k] - s[k - 1]);
            if (2.0 * kPi - gap >= kPi)
                for (uint32_t b : ring) ring_ok[b] = 1;
        }
    }
    auto leg_skirt = [&](uint32_t b, size_t hs, const std::vector<uint32_t>& sb) {
        if (!is_leg_root[hs]) return false;
        const double r = ry(b);
        if (r < kSkirtYLo || r > kSkirtYHi || !drooping(b, sb)) return false;
        return skirt_named(b) || ring_ok[b] != 0;
    };
    std::vector<uint32_t> sub;
    std::vector<uint32_t> face_minor;
    for (uint32_t b : sk.topo) {
        if (dead(b)) {
            bc.cls[b] = BONE_CLASS_NONPHYSICAL;
            continue;
        }
        if (major[b]) {
            bc.cls[b] = own[b] >= kDeadVerts ? BONE_CLASS_BODY_MAJOR : BONE_CLASS_NONPHYSICAL;  // 无蒙皮的祖先 = 控制 / 中心骨
            continue;
        }
        const int32_t p = parent_of(b);
        if (p >= 0 && !major[static_cast<size_t>(p)]) {  // 非厚骨子树整体继承顶层附属骨的判定
            bc.cls[b] = bc.cls[static_cast<size_t>(p)];
            bc.body_host[b] = bc.body_host[static_cast<size_t>(p)];
            continue;
        }
        // b 是某个 BODY_MAJOR 骨下的顶层非厚骨（或独立的根）：判定整棵子树
        int32_t host = p;
        if (host < 0) {  // 独立的根：宿主取头位置最近的 BODY_MAJOR 骨，太远则是次级
            double bd = 1e30;
            for (size_t m = 0; m < n; ++m) {
                if (!major[m] || own[m] < kDeadVerts) continue;
                const double d = dist3(hd[b].data(), hd[m].data());
                if (d < bd) {
                    bd = d;
                    host = static_cast<int32_t>(m);
                }
            }
            if (host < 0 || bd > kRootHostReach * H) {
                bc.cls[b] = BONE_CLASS_SECONDARY;
                continue;
            }
        }
        subtree_of(b, sub);
        bool minor = false, face = false;
        const size_t hs = static_cast<size_t>(host);
        if (human && leg_skirt(b, hs, sub)) {
            minor = false;  // 腿根裙摆 -> 次级
        } else if (host != head && sub.size() <= kFaceMaxBones && near_body(sub)) {
            minor = true;
        } else if (in_limb[hs]) {
            double ext = 0;
            for (uint32_t s : sub) ext = std::max(ext, dist3(hd[s].data(), hd[hs].data()));
            minor = sub.size() <= kLimbMinorBones && ext / H < kLimbMinorReach;
        } else {
            const double r = ry(b);
            // 面部 / 皮肉 / 关节过渡骨：点云紧凑，且末梢嵌在周围网格里（成簇的表情骨）。耳环 / 小吊坠是脱离身体主壳的自由端，嵌入度低 -> 保留为链
            const bool hang = host == head && hanging_chain(sub, b);
            if (!hang && sub.size() <= kFaceMaxBones && reach90(sub, b) < kFaceReach && tip_embed(sub) >= kEmbedMin) minor = face = true;
            else if (host == head && sub.size() == 1 && eye_like(b)) minor = face = true;
            else if (sub.size() == 1 && std::fabs(hd[b][0] - xmid) < kNeckMid * H && r >= kNeckYLo && r <= kNeckYHi) minor = true;
            else if (host == head && !hang && sub.size() <= kFaceMaxBones && hd[b][1] < hd[hs][1] + kJawBelow * H) minor = face = true;
            else if (host == head && in_head_cavity(sub, b)) minor = face = true;
            else if (host != head && sub.size() <= kFaceMaxBones && own[b] >= kDeadVerts) {
                // 躯干 / 腿根上的皮肤辅助骨：蒙皮顶点的大半权重在身体主骨上，质心贴着自己的骨头
                const double off = dist3(&fr.cen[static_cast<size_t>(b) * 3u], hd[b].data()) / H;
                minor = off < kHelperOff && bodyfrac(sub) >= kHelperBodyFrac;
            }
        }
        if (minor) {
            bc.cls[b] = BONE_CLASS_BODY_MINOR;
            bc.body_host[b] = host;
            if (face && host == head) face_minor.push_back(b);
        } else {
            bc.cls[b] = BONE_CLASS_SECONDARY;
        }
    }

    // ---- 前向（水平）：面部骨相对头骨头的平均偏移；体轴中心 z：中面带内躯干骨的平均 z
    if (face_minor.size() >= 3) {
        double fx = 0, fz = 0;
        for (uint32_t b : face_minor) {
            fx += static_cast<double>(hd[b][0]) - hd[static_cast<size_t>(head)][0];
            fz += static_cast<double>(hd[b][2]) - hd[static_cast<size_t>(head)][2];
        }
        const double m = std::sqrt(fx * fx + fz * fz);
        if (m > 0.005 * H * static_cast<double>(face_minor.size())) {
            fr.has_forward = true;
            fr.fx = fx / m;
            fr.fz = fz / m;
        }
    }
    double zs = 0;
    int zc = 0;
    for (size_t b = 0; b < n; ++b) {
        if (bc.cls[b] != BONE_CLASS_BODY_MAJOR) continue;
        const double r = ry(b);
        if (r < 0.35 || r > 0.90 || std::fabs(hd[b][0] - xmid) >= kMidBand * H) continue;
        zs += hd[b][2];
        ++zc;
    }
    fr.cz = zc ? zs / zc : zmid;
    if (human) {  // 身体宿主区（头 / 臂 / 其余），供链分类判断“挂在头上”；只用拓扑、权重、分类结果
        std::vector<uint8_t> in_arm(n, 0);
        for (int32_t r : arm_roots) mark_subtree(r, in_arm);
        fr.zone.assign(n, 0);
        for (uint32_t b : sk.topo) {  // 拓扑序：父骨先于子骨
            const int32_t p = parent_of(b);
            uint8_t z = p >= 0 ? fr.zone[static_cast<size_t>(p)] : uint8_t{0};
            if (bc.cls[b] == BONE_CLASS_BODY_MAJOR) z = static_cast<int32_t>(b) == head ? 1 : in_arm[b] ? 2 : 3;
            else if (bc.cls[b] == BONE_CLASS_BODY_MINOR && bc.body_host[b] >= 0) z = fr.zone[static_cast<size_t>(bc.body_host[b])];
            fr.zone[b] = z;
        }
        // 腿区标记持久化：与上面的腿部识别同源（leg_roots + mark_subtree），不另设判据
        fr.in_leg.assign(n, 0);
        for (int32_t r : leg_roots) mark_subtree(r, fr.in_leg);
    }
    bc.valid = true;
    return true;
}

bool ensure_classification(ModelState& st, const RuleSet& rules) {
    if (st.bone_class.valid) return true;
    if (st.hostin_phys || !st.has_skel || !st.skin.valid) return false;  // PMX 模式、无蒙皮：不分类
    double up[3] = {0, 1, 0};
    if (st.has_world_up) convert_dir_d(st.conv, st.world_up_host, up);  // 宿主空间 -> 权威空间
    else if (st.has_arm_up) convert_dir_d(st.conv, st.arm_up_host, up);  // 由 arm_world 派生（显式 set_world_up 优先）
    classify_skeleton(st.skel, st.skin, rules, up, st.bone_class, st.frame);
    return st.bone_class.valid;
}

void classify_chain_presets(const Skeleton& sk, const BodyFrame* fr, const PresetSet& presets, int32_t def,
                             const std::vector<uint32_t>& idx, const std::vector<uint8_t>& mode, std::vector<ChainTopo>& chains) {
    const int32_t p_skirt = presets.find("skirt"), p_long = presets.find("long_hair"), p_pony = presets.find("ponytail"),
                  p_bust = presets.find("breast"), p_short = presets.find("short_hair"), p_ribbon = presets.find("ribbon"),
                  p_stiff = presets.find("stiff_accessory"), p_acc = presets.find("accessory");
    double ymin = 0, H = 0, xmid = 0, cz = 0;
    const bool framed = fr && fr->valid;
    const bool human = framed && fr->human;
    auto canon = [&](const float* p, double o[3]) {  // 权威空间 -> 体型坐标系 (x 横向, y 向上, z 前后)；无体型坐标系时即权威空间 +Y 向上
        for (int k = 0; k < 3; ++k) {
            const double* e = framed ? (k == 0 ? fr->ex : k == 1 ? fr->ey : fr->ez) : nullptr;
            o[k] = e ? e[0] * p[0] + e[1] * p[1] + e[2] * p[2] : p[k];
        }
    };
    if (framed) {
        ymin = fr->ymin;
        H = fr->H;
        xmid = fr->xmid;
        cz = fr->cz;
    } else {
        double band_lo = -1e30, band_hi = 1e30;
        if (sk.bones.size() >= 20u) {
            std::vector<double> ys;
            ys.reserve(sk.bones.size());
            for (size_t i = 0; i < sk.bones.size(); ++i) {
                double o[3];
                canon(sk.bones[i].head, o);
                ys.push_back(o[1]);
            }
            std::sort(ys.begin(), ys.end());
            const size_t pad = std::max<size_t>(1u, ys.size() / 20u);
            const double qlo = ys[pad], qhi = ys[ys.size() - 1u - pad];
            const double qspan = qhi - qlo;
            if (qspan > 0.1) {
                band_lo = qlo - 1.5 * qspan;
                band_hi = qhi + 1.5 * qspan;
            }
        }
        double ymax = 0, xs = 0, zs = 0;
        size_t used = 0;
        for (size_t i = 0; i < sk.bones.size(); ++i) {
            double o[3];
            canon(sk.bones[i].head, o);
            if (o[1] < band_lo || o[1] > band_hi) continue;
            if (used == 0 || o[1] < ymin) ymin = o[1];
            if (used == 0 || o[1] > ymax) ymax = o[1];
            xs += o[0];
            zs += o[2];
            ++used;
        }
        H = ymax - ymin;
        if (used > 0) {
            xmid = xs / static_cast<double>(used);
            cz = zs / static_cast<double>(used);
        }
    }
    struct Info {
        double ry = 0, len = 0, lenm = 0, x = 0, y = 0, z = 0, drop = 0;
        double real_len = 0, drop_real = 0, first_up = 0;  // 仅实骨头部（不含末骨合成叶尾）：折线长（米）/ 垂落（身高单位）/ 首段仰角正弦
        uint32_t nn = 0;
    };
    std::vector<Info> info(idx.size());
    for (size_t k = 0; k < idx.size(); ++k) {
        const ChainTopo& c = chains[idx[k]];
        const std::vector<Vec3f> P = chain_node_positions(sk, c, false);
        Info& f = info[k];
        f.nn = static_cast<uint32_t>(P.size());
        for (size_t i = 1; i < P.size(); ++i) {
            double d2 = 0;
            for (int a = 0; a < 3; ++a) {
                const double d = static_cast<double>(P[i][a]) - P[i - 1][a];
                d2 += d * d;
            }
            f.len += std::sqrt(d2);
        }
        double o[3];
        canon(sk.bones[c.bones.front()].head, o);
        f.x = o[0];
        f.y = o[1];
        f.z = o[2];
        f.ry = H > 1e-9 ? (f.y - ymin) / H : -1.0;
        double e[3] = {0, f.y, 0};
        if (!P.empty()) canon(P.back().data(), e);
        f.drop = f.y - e[1];
        {  // 实骨头部几何：按链序从左到右累加，保证确定性
            const size_t nb = c.bones.size();
            double prev[3] = {0, 0, 0};
            double y0 = 0, yl = 0;
            for (size_t i = 0; i < nb; ++i) {
                double q[3];
                canon(sk.bones[c.bones[i]].head, q);
                if (i == 0) y0 = q[1];
                yl = q[1];
                if (i > 0) {
                    double d2 = 0;
                    for (int a = 0; a < 3; ++a) d2 += (q[a] - prev[a]) * (q[a] - prev[a]);
                    f.real_len += std::sqrt(d2);
                    if (i == 1) {
                        const double dy = q[1] - prev[1];
                        f.first_up = d2 > 1e-18 ? dy / std::sqrt(d2) : 0.0;
                    }
                }
                for (int a = 0; a < 3; ++a) prev[a] = q[a];
            }
            f.drop_real = H > 1e-9 ? (y0 - yl) / H : 0.0;
        }
        f.lenm = f.len;  // 米（权威单位）
        f.len = H > 1e-9 ? f.len / H : 0.0;  // 此后 len 以身高为单位
        f.drop = H > 1e-9 ? f.drop / H : 0.0;
    }
    // 0 = 保持名字给的预设（或饰品默认），1 裙，2 长发，3 马尾，4 胸，5 短发，6 丝带布条，7 硬饰品（头顶翘立多骨）
    // mode：0 名字不命中（全部几何判定）；1 名字命中泛指 hair（默认长发，几何细分短发 / 马尾）；2 名字命中饰品（长柔链升级为 ribbon）
    std::vector<uint8_t> kind(idx.size(), 0);
    std::vector<int32_t> idx_of_chain(chains.size(), -1);
    for (size_t k = 0; k < idx.size(); ++k) idx_of_chain[idx[k]] = static_cast<int32_t>(k);
    auto mirrored = [&](size_t a, const auto& pred) {
        for (size_t b = 0; b < idx.size(); ++b) {
            if (b == a || !pred(b)) continue;
            if (std::fabs(info[a].x + info[b].x - 2.0 * xmid) < kMirrorTol * H && std::fabs(info[a].y - info[b].y) < kMirrorTol * H &&
                std::fabs(info[a].z - info[b].z) < kMirrorTol * H)
                return true;
        }
        return false;
    };
    // 胸（只在识别出人形时）：前胸两侧成对的 1~2 节短骨
    if (human && p_bust >= 0) {
        auto bust_like = [&](size_t k) {
            const Info& f = info[k];
            const ChainTopo& c = chains[idx[k]];
            if (mode[k] != 0 || c.parent_chain >= 0 || f.nn > kBustMaxNodes || f.len >= kBustMaxLen || f.ry < kBustYLo || f.ry > kBustYHi) return false;
            if (f.drop > kBustDroop * f.len) return false;  // 下垂衣片（外套前片、领片）
            const double dx = std::fabs(f.x - xmid) / H;
            if (dx < kBustDxLo || dx > kBustDxHi) return false;
            if (fr->has_forward) {
                const float* cn = &fr->cen[static_cast<size_t>(c.bones.front()) * 3u];
                if (((cn[0] - xmid) * fr->fx + (cn[2] - cz) * fr->fz) / H <= kBustFront) return false;
            }
            return true;
        };
        for (size_t k = 0; k < idx.size(); ++k)
            if (bust_like(k) && mirrored(k, bust_like)) kind[k] = 4;
    }
    // 裙：先按 anchor_bone 分组判定单锚骨裙环（>= 4 条且环绕体轴张角 >= 120°），避免挂在 Spine / 独立挂骨上的后腰丝带或挂饰
    // 被误吸进 Hips 主裙环并污染闭合裙壳；若无任何单锚骨独立成环（如前后左右裙片分挂多骨），再回退到跨父骨合并判环。
    {
        std::vector<size_t> ring;
        for (size_t k = 0; k < idx.size(); ++k)
            if (mode[k] == 0 && kind[k] == 0 && chains[idx[k]].parent_chain < 0 && info[k].ry >= kSkirtYLo && info[k].ry <= kSkirtYHi && info[k].drop >= kSkirtDrop)
                ring.push_back(k);
        auto ring_arc_ok = [&](const std::vector<size_t>& grp) -> bool {
            if (grp.size() < kSkirtMinChains) return false;
            double cx = xmid, czz = cz;
            if (!human) {
                cx = czz = 0;
                for (size_t k : grp) {
                    cx += info[k].x;
                    czz += info[k].z;
                }
                cx /= static_cast<double>(grp.size());
                czz /= static_cast<double>(grp.size());
            }
            std::vector<double> ang;
            ang.reserve(grp.size());
            for (size_t k : grp) ang.push_back(std::atan2(info[k].z - czz, info[k].x - cx));
            std::sort(ang.begin(), ang.end());
            double gap = ang.front() + 2.0 * 3.14159265358979323846 - ang.back();
            for (size_t i = 1; i < ang.size(); ++i) gap = std::max(gap, ang[i] - ang[i - 1]);
            return 2.0 * 3.14159265358979323846 - gap >= kSkirtArc;
        };
        bool found_per_anchor = false;
        std::vector<int32_t> seen_anc;
        for (size_t k : ring) {
            const int32_t anc = chains[idx[k]].anchor_bone;
            if (std::find(seen_anc.begin(), seen_anc.end(), anc) != seen_anc.end()) continue;
            seen_anc.push_back(anc);
            std::vector<size_t> grp;
            for (size_t m : ring)
                if (chains[idx[m]].anchor_bone == anc) grp.push_back(m);
            if (ring_arc_ok(grp)) {
                found_per_anchor = true;
                for (size_t m : grp) kind[m] = 1;
            }
        }
        if (!found_per_anchor && ring_arc_ok(ring)) {
            for (size_t k : ring) kind[k] = 1;
        }
    }
    // 头顶翘立多骨硬饰品（kind 7 -> stiff_accessory）：纯几何、只看实骨头部；单骨链（实骨数 1）绝不触发
    for (size_t k = 0; k < idx.size(); ++k) {
        if (kind[k] != 0) continue;
        const ChainTopo& c = chains[idx[k]];
        const Info& f = info[k];
        if (c.parent_chain >= 0 || c.bones.size() < 2u || c.bones.size() > 4u) continue;
        if (f.ry >= 0.88 && f.real_len >= 0.02 && f.first_up > 0.15 && f.drop_real <= 0.01) kind[k] = 7;
    }
    // 链是否挂在头上：有可靠人形宿主区时看拓扑（头骨及其面部附属为头，臂 / 躯干不是，高抬的手臂也不是）；
    // 缺少人形分类或宿主时回退 kHeadZone 高度判据（ry > 0.75）
    auto on_head = [&](size_t k) {
        if (human && fr->zone.size() == sk.bones.size()) {
            const int32_t a = chains[idx[k]].anchor_bone;
            if (a >= 0) {
                const uint8_t z = fr->zone[static_cast<size_t>(a)];
                if (z != 0) return z == 1;
            }
        }
        return info[k].ry > kHeadZone;
    };
    // 柔性长条 / 头发 / 丝带布条：名字未命中的按几何；命中泛指 hair 细分短/长发；命中饰品的长柔链升级为 ribbon（不混入长发）
    for (size_t k = 0; k < idx.size(); ++k) {
        if (kind[k] != 0) continue;
        const Info& f = info[k];
        if (mode[k] == 2) {
            // 挂在头上的链：drop_real 与实骨折线长门槛（硬头饰不升丝带）；其余（臂、躯干等）恢复前条件
            if (on_head(k)) {
                if (f.drop_real > 0.02 && (f.nn >= kLongNodes || (f.nn >= kLongNodes2 && f.real_len > kAccLongLen))) kind[k] = 6;
            } else if (f.nn >= kLongNodes || (f.nn >= kLongNodes2 && f.lenm > kAccLongLen)) {
                kind[k] = 6;
            }
        } else if (mode[k] == 1) {
            kind[k] = f.len < kShortHairLen ? 5 : 2;
        } else if (f.ry > kHeadZone) {
            if (f.nn >= kHeadHairNodes || f.len > kHeadHairLen)
                kind[k] = (f.len < kShortHairLen && f.nn < kLongNodes) ? 5 : 2;
        } else if (f.nn >= kLongNodes || (f.nn >= kLongNodes2 && f.len > kLongLen)) {
            kind[k] = 6;
        }
    }
    // 左右成对的链同类：镜像伙伴（同命名状态、节数差 <= 1）已判长发 / 短发 / 丝带则跟随其具体类别
    {
        const std::vector<uint8_t> k0 = kind;
        for (size_t k = 0; k < idx.size(); ++k) {
            if (k0[k] != 0 || mode[k] == 1) continue;
            for (size_t b = 0; b < idx.size(); ++b) {
                if (b == k || mode[b] != mode[k] || (k0[b] != 2 && k0[b] != 5 && k0[b] != 6)) continue;
                if (info[b].nn > info[k].nn + 1 || info[k].nn > info[b].nn + 1) continue;
                if (std::fabs(info[k].x + info[b].x - 2.0 * xmid) < kMirrorTol * H &&
                    std::fabs(info[k].y - info[b].y) < kMirrorTol * H &&
                    std::fabs(info[k].z - info[b].z) < kMirrorTol * H) {
                    kind[k] = k0[b];
                    break;
                }
            }
        }
    }
    // 头区短刘海/鬓发同簇归并：高挂且朝下垂落的未命中短链，若紧邻已判 short_hair 的头区发链（< 0.05 H）则归入 short_hair
    {
        const std::vector<uint8_t> k1 = kind;
        for (size_t k = 0; k < idx.size(); ++k) {
            if (mode[k] != 0 || k1[k] != 0 || chains[idx[k]].parent_chain >= 0) continue;
            const Info& f = info[k];
            if (f.ry <= kBangsYLo || f.drop < kBangsDrop) continue;
            for (size_t b = 0; b < idx.size(); ++b) {
                if (b == k || mode[b] == 2 || k1[b] != 5) continue;
                const double dx = f.x - info[b].x, dy = f.y - info[b].y, dz = f.z - info[b].z;
                if (std::sqrt(dx * dx + dy * dy + dz * dz) < kBangsNear * H) {
                    kind[k] = 5;
                    break;
                }
            }
        }
    }
    // 马尾（头区的头发类链）：高挂且成对的侧边长链（排除跨中线连续排列的后发帘）；或单条居中的长链（同高度带无其他独立发根）
    {
        std::vector<uint8_t> hairlike(idx.size(), 0), in_curtain(idx.size(), 0);
        for (size_t k = 0; k < idx.size(); ++k) hairlike[k] = (kind[k] == 2 || kind[k] == 5) && info[k].ry > kPonyYLo;
        // 识别跨中线连续后发帘：高挂长发束按发根距 < kHairCurtainGap * H 连通聚类，含 >= 3 束且横跨中面两侧者归普通长发而非双马尾
        std::vector<uint8_t> vis(idx.size(), 0);
        const double gap_lim = kHairCurtainGap * H;
        for (size_t k = 0; k < idx.size(); ++k) {
            if (vis[k] || !hairlike[k] || info[k].len <= kPonyLen) continue;
            std::vector<size_t> comp{k};
            vis[k] = 1;
            for (size_t head_i = 0; head_i < comp.size(); ++head_i) {
                const Info& a = info[comp[head_i]];
                for (size_t b = 0; b < idx.size(); ++b) {
                    if (vis[b] || !hairlike[b] || info[b].len <= kPonyLen) continue;
                    const double dx = a.x - info[b].x, dy = a.y - info[b].y, dz = a.z - info[b].z;
                    if (std::sqrt(dx * dx + dy * dy + dz * dz) < gap_lim) {
                        vis[b] = 1;
                        comp.push_back(b);
                    }
                }
            }
            if (comp.size() >= 3u) {
                double xmin_c = 1e30, xmax_c = -1e30;
                for (size_t c : comp) {
                    xmin_c = std::min(xmin_c, info[c].x);
                    xmax_c = std::max(xmax_c, info[c].x);
                }
                if (xmin_c < xmid - 0.02 * H && xmax_c > xmid + 0.02 * H) {
                    for (size_t c : comp) in_curtain[c] = 1;
                }
            }
        }
        for (size_t k = 0; k < idx.size(); ++k) {
            if (!hairlike[k] || in_curtain[k]) continue;
            const Info& f = info[k];
            if (f.len > kPonyLen && std::fabs(f.x - xmid) > 0.015 * H &&
                mirrored(k, [&](size_t b) { return hairlike[b] && !in_curtain[b] && info[b].len > kPonyLen && std::fabs(info[b].x - xmid) > 0.015 * H; })) {
                kind[k] = 3;
                continue;
            }
            if (f.nn < kPony1Nodes || f.len <= kPony1Len) continue;
            if (fr && fr->has_forward && ((f.x - xmid) * fr->fx + (f.z - cz) * fr->fz) / H > kBustFront) continue;  // 头骨后方
            bool alone = true;
            for (size_t b = 0; b < idx.size() && alone; ++b) {
                if (b == k || !hairlike[b]) continue;
                const Info& g = info[b];
                const double dx = f.x - g.x, dy = f.y - g.y, dz = f.z - g.z;
                if (std::fabs(dy) < kPonyBand * H && std::sqrt(dx * dx + dy * dy + dz * dz) >= kPonyCluster) alone = false;
            }
            if (alone) kind[k] = 3;
        }
    }
    // 同源发束继承与同侧共根马尾聚类（纯拓扑/几何，STRIP_NAMES=1 同样生效；显式非发规则 mode==2 绝不继承头发预设）
    {
        auto eff_kind = [&](uint32_t ci) -> uint8_t {
            const int32_t k = idx_of_chain[ci];
            if (k >= 0) return kind[static_cast<size_t>(k)];
            const int32_t pi = chains[ci].preset_index;
            if (p_pony >= 0 && pi == p_pony) return 3;
            if (p_long >= 0 && pi == p_long) return 2;
            if (p_short >= 0 && pi == p_short) return 5;
            if (p_ribbon >= 0 && pi == p_ribbon) return 6;
            return 0;
        };
        auto propagate_parent = [&]() {
            for (int iter = 0; iter < 8; ++iter) {
                bool changed = false;
                for (size_t k = 0; k < idx.size(); ++k) {
                    if (mode[k] == 2) continue;
                    const int32_t pc = chains[idx[k]].parent_chain;
                    if (pc < 0 || static_cast<size_t>(pc) >= chains.size()) continue;
                    const uint8_t pk = eff_kind(static_cast<uint32_t>(pc));
                    if (pk == 3 && kind[k] != 3) {
                        kind[k] = 3;
                        changed = true;
                    } else if ((pk == 2 || pk == 5) && kind[k] == 0) {
                        kind[k] = pk;
                        changed = true;
                    }
                }
                if (!changed) break;
            }
        };
        propagate_parent();
        // 同侧共根附属发束（例如紧贴马尾根部 < 0.04 H 的顶簇/副束）继承马尾预设
        struct PonyRoot { double x, y, z; };
        std::vector<PonyRoot> proots;
        for (size_t ci = 0; ci < chains.size(); ++ci) {
            if (chains[ci].parent_chain >= 0 || chains[ci].bones.empty()) continue;
            if (eff_kind(static_cast<uint32_t>(ci)) != 3) continue;
            double o[3];
            canon(sk.bones[chains[ci].bones.front()].head, o);
            const double ry = H > 1e-9 ? (o[1] - ymin) / H : -1.0;
            if (ry > kPonyYLo && std::fabs(o[0] - xmid) > 0.015 * H) proots.push_back({o[0], o[1], o[2]});
        }
        if (!proots.empty()) {
            bool any_near = false;
            for (size_t k = 0; k < idx.size(); ++k) {
                if (mode[k] == 2 || (kind[k] != 2 && kind[k] != 5)) continue;
                const Info& f = info[k];
                if (f.ry <= kHeadZone || f.nn < 4) continue;
                for (const PonyRoot& pr : proots) {
                    if ((f.x - xmid) * (pr.x - xmid) <= 0.0) continue;
                    const double dx = f.x - pr.x, dy = f.y - pr.y, dz = f.z - pr.z;
                    if (std::sqrt(dx * dx + dy * dy + dz * dz) < kPonyNear * H) {
                        kind[k] = 3;
                        any_near = true;
                        break;
                    }
                }
            }
            if (any_near) propagate_parent();
        }
    }
    for (size_t k = 0; k < idx.size(); ++k) {
        int32_t p = mode[k] == 0 ? def : chains[idx[k]].preset_index;  // 名字已命中的链：不升级 / 细分时保持名字给的预设
        if (kind[k] == 1 && p_skirt >= 0) p = p_skirt;
        else if (kind[k] == 2 && p_long >= 0) p = p_long;
        else if (kind[k] == 3) p = p_pony >= 0 ? p_pony : (p_long >= 0 ? p_long : p);
        else if (kind[k] == 4) p = p_bust;
        else if (kind[k] == 5) p = p_short >= 0 ? p_short : (p_long >= 0 ? p_long : p);
        else if (kind[k] == 6) p = p_ribbon >= 0 ? p_ribbon : (p_long >= 0 ? p_long : p);
        else if (kind[k] == 7) p = p_stiff >= 0 ? p_stiff : (p_acc >= 0 ? p_acc : p);  // 无 stiff_accessory 时回落 accessory
        chains[idx[k]].preset_index = p;
    }
}

}  // namespace miyura_rig
