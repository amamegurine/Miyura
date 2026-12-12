// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 4.7 模型构建：由链、预设曲线、碰撞体选择生成完整的 MiyuraModelDesc 与索引映射表，并用核心 miyura_create 验证。
#include <algorithm>
#include <charconv>
#include <cmath>
#include <cstring>

#include "c3_screen.h"
#include "hostconv.h"
#include "rigmodel.h"
#include "miyura/miyura_field_codes.h"
#include "x9_auto.h"

namespace miyura_rig {

namespace {

bool fail(Error& e, uint32_t code, uint32_t kind, int32_t chain, int32_t node = -1) {
    e = Error();
    e.code = code;
    e.object_kind = kind;
    e.object_index = chain;
    e.chain_index = chain;
    e.node_index = node;
    return false;
}

constexpr uint32_t kNodeCurves = CURVE_COUNT;

// 预设里的 float 参数按其最短十进制写法还原成 double（0.035f -> 0.035），使曲率缩放的双精度算式与历史常量逐位一致
double decimal_double(float f) {
    char buf[40];
    const auto r = std::to_chars(buf, buf + sizeof(buf), f);
    double d = static_cast<double>(f);
    if (r.ec == std::errc()) std::from_chars(buf, r.ptr, d);
    return d;
}

}  // namespace

// 输出槽位（直接构建与资产读入共用）：骨骼世界姿态 = 节点矩阵 * (节点静止帧^-1 * 静止骨骼矩阵)。
// 要求 m.layout、m.model_bones 已就位；frames[mi][k] 为链 mi 第 k 个节点的世界静止帧。
void build_out_slots(const Skeleton& sk, const std::vector<std::vector<Mat>>& frames, BuiltModel& m) {
    for (uint32_t mi = 0; mi < m.layout.size(); ++mi) {
        const Layout& ly = m.layout[mi];
        for (uint32_t k = 0; k < m.model_bones[mi].size(); ++k) {
            const uint32_t b = m.model_bones[mi][k];
            const Mat& F = frames[mi][k];
            double Rt[3][3], ti[3];
            for (int r = 0; r < 3; ++r)
                for (int cc = 0; cc < 3; ++cc) Rt[r][cc] = F.m[4 * cc + r];
            for (int r = 0; r < 3; ++r)
                ti[r] = -(((Rt[r][0] * F.m[3]) + (Rt[r][1] * F.m[7])) + (Rt[r][2] * F.m[11]));
            OutSlot s{};
            s.bone = b;
            s.model_chain = mi;
            s.node = k;
            s.flat_node = ly.first_flat_node + k;
            const float* B = sk.bones[b].rest;
            for (int r = 0; r < 3; ++r)
                for (int cc = 0; cc < 4; ++cc) {
                    double v = ((Rt[r][0] * B[0 * 4 + cc]) + (Rt[r][1] * B[1 * 4 + cc])) + (Rt[r][2] * B[2 * 4 + cc]);
                    if (cc == 3) v += ti[r];
                    s.node_to_bone[4 * r + cc] = to_f32(v);
                }
            s.node_to_bone[12] = s.node_to_bone[13] = s.node_to_bone[14] = 0.0f;
            s.node_to_bone[15] = 1.0f;
            m.slots.push_back(s);
        }
    }
}

bool sample_radii(const Preset& p, uint32_t n, std::vector<float>& out) {
    out.assign(n, 0.0f);
    Error e;
    return sample_curve(p.curves[CURVE_COLLISION_RADIUS], n, nullptr, out.data(), e);
}

namespace {

// 目标（模型链 mi, 节点 / 终端）的静止世界位置（double）
bool orient_target_pos(const BuiltModel& m, const std::vector<std::vector<Mat>>& frames, uint32_t mi, uint32_t node,
                       uint32_t term, double out[3]) {
    if (mi >= frames.size()) return false;
    Mat F;
    if (term) {
        if (!m.chains[mi].has_terminal_bone || node != 0) return false;
        F = terminal_frame(frames[mi].back(), m.chains[mi].terminal_length);
    } else {
        if (node >= frames[mi].size()) return false;
        F = frames[mi][node];
    }
    out[0] = F.m[3];
    out[1] = F.m[7];
    out[2] = F.m[11];
    return true;
}

// 由五个目标静止位置与节点静止帧反算 local_correction = B^-1 * F（M_out = B * M_ref）；退化返回 false
bool orient_correction(const double pN[3], const double pU[3], const double pD[3], const double pL[3], const double pR[3],
                       const Mat& F, MiyuraMat4x4& out) {
    double a[3], v[3], b[3], c[3];
    for (int k = 0; k < 3; ++k) {
        a[k] = pD[k] - pU[k];
        v[k] = pR[k] - pL[k];
    }
    const double qa = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
    if (!(qa > 1e-10)) return false;
    for (double& x : a) x /= std::sqrt(qa);
    b[0] = a[1] * v[2] - a[2] * v[1];
    b[1] = a[2] * v[0] - a[0] * v[2];
    b[2] = a[0] * v[1] - a[1] * v[0];
    const double qb = b[0] * b[0] + b[1] * b[1] + b[2] * b[2];
    if (!(qb > 1e-10)) return false;
    for (double& x : b) x /= std::sqrt(qb);
    c[0] = b[1] * a[2] - b[2] * a[1];
    c[1] = b[2] * a[0] - b[0] * a[2];
    c[2] = b[0] * a[1] - b[1] * a[0];
    const double qc = c[0] * c[0] + c[1] * c[1] + c[2] * c[2];
    if (!(qc > 1e-10)) return false;
    for (double& x : c) x /= std::sqrt(qc);
    // B 的列：c, b, a, pN；B^-1 = [R^T, -R^T pN]
    const double* cols[3] = {c, b, a};
    double Bi[12];
    for (int r = 0; r < 3; ++r) {
        double t = 0.0;
        for (int k = 0; k < 3; ++k) {
            Bi[4 * r + k] = cols[r][k];
            t += cols[r][k] * pN[k];
        }
        Bi[4 * r + 3] = -t;
    }
    for (int r = 0; r < 3; ++r)
        for (int k = 0; k < 4; ++k) {
            double s = Bi[4 * r + 3] * (k == 3 ? 1.0 : 0.0);
            for (int j = 0; j < 3; ++j) s += Bi[4 * r + j] * static_cast<double>(F.m[4 * j + k]);
            out.m[4 * r + k] = static_cast<float>(s);
            if (!std::isfinite(out.m[4 * r + k])) return false;
        }
    out.m[12] = out.m[13] = out.m[14] = 0.0f;
    out.m[15] = 1.0f;
    return true;
}

}  // namespace

bool assign_orient_refs(const ModelState& st, const PresetSet& presets, const std::vector<std::vector<Mat>>& frames,
                        BuiltModel& m, Error& err) {
    const size_t M = m.chains.size();
    struct Ref {
        uint32_t mi[5], node[5], term[5];
    };
    std::map<std::pair<uint32_t, uint32_t>, Ref> want;  // (模型链, 节点) -> 目标（模型链序）
    // 1. 预设 auto_orient_ref：同预设链按方位角成闭环
    std::map<int32_t, std::vector<uint32_t>> rings;
    for (uint32_t mi = 0; mi < M; ++mi) {
        const ChainTopo& c = st.chains[m.src_of_model[mi]];
        if (c.preset_index < 0 || static_cast<size_t>(c.preset_index) >= presets.presets.size()) continue;
        if (presets.presets[static_cast<size_t>(c.preset_index)].auto_orient_ref) rings[c.preset_index].push_back(mi);
    }
    for (auto& kv : rings) {
        std::vector<uint32_t>& ch = kv.second;
        if (ch.size() < 3) continue;
        double cx = 0, cz = 0;
        for (uint32_t mi : ch) {
            cx += frames[mi][0].m[3];
            cz += frames[mi][0].m[11];
        }
        cx /= static_cast<double>(ch.size());
        cz /= static_cast<double>(ch.size());
        std::stable_sort(ch.begin(), ch.end(), [&](uint32_t x, uint32_t y) {
            return std::atan2(frames[x][0].m[11] - cz, frames[x][0].m[3] - cx) <
                   std::atan2(frames[y][0].m[11] - cz, frames[y][0].m[3] - cx);
        });
        const size_t K = ch.size();
        for (size_t k = 0; k < K; ++k) {
            const uint32_t mi = ch[k], ml = ch[(k + K - 1) % K], mr = ch[(k + 1) % K];
            const uint32_t N = m.chains[mi].node_count;
            for (uint32_t i = 1; i < N; ++i) {
                Ref r{};
                const uint32_t nl = std::min(i, m.chains[ml].node_count - 1u), nr = std::min(i, m.chains[mr].node_count - 1u);
                const uint32_t mis[5] = {mi, mi, mi, ml, mr};
                const uint32_t nodes[5] = {i, i - 1u, i + 1u < N ? i + 1u : i, nl, nr};
                for (int j = 0; j < 5; ++j) {
                    r.mi[j] = mis[j];
                    r.node[j] = nodes[j];
                    r.term[j] = 0;
                }
                want[{mi, i}] = r;
            }
        }
    }
    // 2. 显式设置（覆盖自动值）
    if (!st.ov.orient.empty()) {
        std::map<uint32_t, uint32_t> mi_of_root;
        for (uint32_t mi = 0; mi < M; ++mi) {
            const ChainTopo& c = st.chains[m.src_of_model[mi]];
            if (!c.bones.empty()) mi_of_root[c.bones.front()] = mi;
        }
        for (const auto& kv : st.ov.orient) {
            const auto own = mi_of_root.find(kv.first.first);
            if (own == mi_of_root.end()) continue;  // 本链未参与构建：忽略
            const uint32_t mi = own->second, i = kv.first.second;
            if (i < 1 || i >= m.chains[mi].node_count) return fail(err, CODE_BAD_CHAIN_REF, OBJ_NODE, static_cast<int32_t>(mi));
            Ref r{};
            for (int j = 0; j < 5; ++j) {
                const auto t = mi_of_root.find(kv.second[j].root);
                if (t == mi_of_root.end()) return fail(err, CODE_BAD_CHAIN_REF, OBJ_CHAIN, static_cast<int32_t>(mi));
                r.mi[j] = t->second;
                r.node[j] = kv.second[j].node;
                r.term[j] = kv.second[j].term;
            }
            want[{mi, i}] = r;
        }
    }
    // 3. 写入节点（静止退化的节点不启用）
    for (const auto& kv : want) {
        const uint32_t mi = kv.first.first, i = kv.first.second;
        const Ref& r = kv.second;
        double p[5][3];
        for (int j = 0; j < 5; ++j)
            if (!orient_target_pos(m, frames, r.mi[j], r.node[j], r.term[j], p[j]))
                return fail(err, CODE_BAD_CHAIN_REF, OBJ_NODE, static_cast<int32_t>(mi));
        MiyuraOrientRefDesc o{};
        if (!orient_correction(p[0], p[1], p[2], p[3], p[4], frames[mi][i], o.local_correction)) continue;
        o.enabled = 1;
        MiyuraNodeRef* t[5] = {&o.target_n, &o.target_u, &o.target_d, &o.target_l, &o.target_r};
        for (int j = 0; j < 5; ++j) {
            t[j]->chain_index = r.mi[j];
            t[j]->node_index = r.node[j];
            t[j]->is_terminal = static_cast<uint8_t>(r.term[j]);
        }
        m.nodes[mi][i - 1u].orient_ref = o;
    }
    return true;
}

bool build_model(const ModelState& st, const PresetSet& presets, const BuildOptions& opt, BuiltModel& out, Error& err) {
    const Skeleton& sk = st.skel;
    const bool terminal_mode = (opt.flags & MIYURA_RIG_BUILD_TERMINAL_LAST_BONE) != 0;
    const bool by_arc = (opt.flags & MIYURA_RIG_BUILD_SAMPLE_BY_ARC_LENGTH) != 0;
    const bool expand = (opt.flags & MIYURA_RIG_BUILD_EXPAND_HINGE_TO_REST) != 0;
    // 铰链始终以静止角为中心（MIYURA_RIG_BUILD_HINGE_RELATIVE_TO_REST 标志仍被接受，但已为默认，不再改变行为）

    BuiltModel m;
    m.profile_version = opt.profile_version;
    const size_t S = st.chains.size();
    m.model_of_src.assign(S, -1);
    for (size_t c = 0; c < S; ++c) {
        if (st.chains[c].skip_reason == 0) {
            m.model_of_src[c] = static_cast<int32_t>(m.src_of_model.size());
            m.src_of_model.push_back(static_cast<uint32_t>(c));
        } else {
            ++m.skipped;
        }
    }
    // 跨链目标：按根骨解析为发现序；有任一目标时，模型链序按“父链、目标链先于本链”稳定拓扑重排，
    // 无目标时链序不变（与逐位相同）
    std::map<uint32_t, uint32_t> src_of_root;
    for (size_t c = 0; c < S; ++c)
        if (!st.chains[c].bones.empty()) src_of_root[st.chains[c].bones.front()] = static_cast<uint32_t>(c);
    std::vector<int32_t> tgt_src(S, -1);
    std::vector<uint8_t> tgt_gate(S, 0);
    bool any_target = false;
    for (size_t c = 0; c < S; ++c) {
        if (st.chains[c].skip_reason != 0 || st.chains[c].bones.empty()) continue;
        const auto it = st.ov.target.find(st.chains[c].bones.front());
        if (it == st.ov.target.end()) continue;
        const auto jt = src_of_root.find(it->second.root);
        if (jt == src_of_root.end() || jt->second == c || st.chains[jt->second].skip_reason != 0)
            return fail(err, CODE_BAD_CHAIN_REF, OBJ_CHAIN, static_cast<int32_t>(c));
        tgt_src[c] = static_cast<int32_t>(jt->second);
        tgt_gate[c] = it->second.gate ? 1u : 0u;
        any_target = true;
    }
    if (any_target) {
        const size_t A = m.src_of_model.size();
        std::vector<uint32_t> order;
        std::vector<uint8_t> placed(S, 0);
        order.reserve(A);
        while (order.size() < A) {
            bool progressed = false;
            for (uint32_t sc : m.src_of_model) {  // 每轮按发现序取第一条依赖已就位的链（稳定）
                if (placed[sc]) continue;
                const int32_t pc = st.chains[sc].parent_chain;
                const bool p_ok = pc < 0 || st.chains[static_cast<size_t>(pc)].skip_reason != 0 || placed[static_cast<size_t>(pc)];
                const bool t_ok = tgt_src[sc] < 0 || placed[static_cast<size_t>(tgt_src[sc])];
                if (p_ok && t_ok) {
                    placed[sc] = 1;
                    order.push_back(sc);
                    progressed = true;
                    break;
                }
            }
            if (!progressed) {
                for (uint32_t sc : m.src_of_model)
                    if (!placed[sc]) return fail(err, CODE_BAD_CHAIN_REF, OBJ_CHAIN, static_cast<int32_t>(sc));
            }
        }
        m.src_of_model = order;
        for (size_t k = 0; k < order.size(); ++k) m.model_of_src[order[k]] = static_cast<int32_t>(k);
    }
    const uint32_t M = static_cast<uint32_t>(m.src_of_model.size());
    if (M == 0) return fail(err, CODE_NO_CHAINS, OBJ_MODEL, -1);  // 专用码（原 EMPTY_VALUE）
    if (M > kMaxChainsModel) return fail(err, CODE_TOO_MANY_CHAINS, OBJ_MODEL, -1);

    m.chains.assign(M, MiyuraChainDesc());
    m.nodes.assign(M, std::vector<MiyuraNodeDesc>());
    m.prim.assign(M, std::vector<MiyuraStaticCollider>());
    m.sec.assign(M, std::vector<MiyuraStaticCollider>());
    std::vector<std::vector<uint32_t>> kept_sec(M);         // 选中的二级层原语下标（与主层同选择规则）
    std::vector<std::vector<float>> kept_sec_r(M);
    m.model_bones.assign(M, std::vector<uint32_t>());
    m.has_radial.assign(M, 0u);
    m.rest_theta0.assign(M, std::vector<float>());
    m.rest_theta1.assign(M, std::vector<float>());
    m.radial.assign(M, Vec3f{});
    m.tail_node.assign(M, 1u);
    m.build_flags = opt.flags;
    std::vector<std::vector<Mat>> frames(M);
    std::vector<std::vector<uint32_t>> kept(M);    // 选中的原语下标
    std::vector<std::vector<float>> kept_r(M);     // 与 kept 并行：按链局部 radius_override（< 0 用 Prim::radius）
    m.min_node.assign(M, std::vector<uint8_t>());  // 与 kept 并行：各碰撞体的起始节点（core C1）
    m.node_mask.assign(M, std::vector<uint64_t>());  // 与 kept 并行：节点排除掩码（全 0 时传 nullptr）
    m.ref_flags.assign(M, std::vector<uint8_t>());  // 与 kept 并行：ROOT_EXIT 自动位（全 0 时 sync_core_desc 传 nullptr）
    const bool auto_root_exit = (opt.flags & MIYURA_RIG_BUILD_DISABLE_AUTO_ROOT_EXIT) == 0u;
    m.chain_flags.assign(M, MIYURA_CHAIN_FLAG_ZERO_INJECT | MIYURA_CHAIN_FLAG_PASSIVE_STIFF);  // 每链标志，x9_auto 可按需叠加 C4/C5
    std::vector<uint32_t> has_child(M, 0);

    uint32_t flat = 0, rest_base = 0, ext_count = 0, term_count = 0, out_slots = 0;
    std::vector<ChainRest> rests(M);
    std::vector<uint32_t> nodes_n(M);
    ExtBuildCtx ec;
    ec.chains.resize(M);

    // 径向铰链的“环中心”：同一预设（带 hinge_radial）各链链根的水平平均位置；同预设链少于 3 条时改用父骨头部指向本链自由节点均值的水平外法线
    struct RingSum { double x = 0, z = 0; uint32_t n = 0; };
    std::map<int32_t, RingSum> rings;
    for (uint32_t mi = 0; mi < M; ++mi) {
        const ChainTopo& c = st.chains[m.src_of_model[mi]];
        if (c.preset_index < 0 || static_cast<size_t>(c.preset_index) >= presets.presets.size() ||
            !presets.presets[static_cast<size_t>(c.preset_index)].hinge_radial.present)
            continue;
        const std::vector<Vec3f> P0 = chain_node_positions(sk, c, terminal_mode);
        if (P0.empty()) continue;
        RingSum& rs = rings[c.preset_index];
        rs.x += static_cast<double>(P0[0][0]);
        rs.z += static_cast<double>(P0[0][2]);
        ++rs.n;
    }

    for (uint32_t mi = 0; mi < M; ++mi) {
        const uint32_t sc = m.src_of_model[mi];
        const ChainTopo& c = st.chains[sc];
        const int32_t isc = static_cast<int32_t>(sc);
        std::vector<Vec3f> P = chain_node_positions(sk, c, terminal_mode);
        const uint32_t N = static_cast<uint32_t>(P.size());
        const bool has_term = c.tail_node && terminal_mode && c.bones.size() >= 2;
        if (N < 2) return fail(err, CODE_CHAIN_TOO_SHORT, OBJ_CHAIN, isc);
        if (N > kMaxNodesModel) return fail(err, CODE_CHAIN_TOO_LONG, OBJ_CHAIN, isc);
        if (c.preset_index < 0 || static_cast<size_t>(c.preset_index) >= presets.presets.size())
            return fail(err, CODE_NO_PRESET, OBJ_CHAIN, isc);
        const Preset& pr = presets.presets[static_cast<size_t>(c.preset_index)];

        // 父变换：上游链节点帧（子链）或外部父骨静止矩阵（外部父链）
        int32_t pm = c.parent_chain >= 0 ? m.model_of_src[static_cast<size_t>(c.parent_chain)] : -1;
        Mat Mp = mat_identity();
        MiyuraChainDesc cd{};
        cd.struct_size = sizeof(MiyuraChainDesc);
        if (pm >= 0) {
            Mp = frames[static_cast<size_t>(pm)][static_cast<size_t>(c.parent_node)];
            cd.has_external_parent = 0;
            cd.parent_ref.chain_index = static_cast<uint32_t>(pm);
            cd.parent_ref.node_index = static_cast<uint32_t>(c.parent_node);
            cd.parent_ref.is_terminal = 0;
            // TERMINAL_LAST_BONE 下挂在父链终端骨上：父变换取终端矩阵（末节点帧沿 +X 平移终端骨长）
            const MiyuraChainDesc& pcd = m.chains[static_cast<size_t>(pm)];
            if (pcd.has_terminal_bone && static_cast<uint32_t>(c.parent_node) + 1u == pcd.node_count) {
                Mp = terminal_frame(Mp, pcd.terminal_length);
                cd.parent_ref.node_index = 0;
                cd.parent_ref.is_terminal = 1;
            }
            has_child[static_cast<size_t>(pm)] = 1;
        } else {
            cd.has_external_parent = 1;
            if (c.parent_bone >= 0) Mp = mat_from(sk.bones[static_cast<size_t>(c.parent_bone)].rest);
            m.external_parent.push_back(c.parent_bone);
        }
        ChainRest& rest = rests[mi];
        // 径向铰链：链根标架的局部 +Y 对准“环中心 -> 链根”的水平外法线（Y 向上，水平面 = XZ）
        Vec3f radial{};
        bool has_radial = false;
        if (pr.hinge_radial.present) {
            double dx = 0, dz = 0;
            bool have_dir = false;
            const auto it = rings.find(c.preset_index);
            if (it != rings.end() && it->second.n >= 3) {
                dx = static_cast<double>(P[0][0]) - it->second.x / it->second.n;
                dz = static_cast<double>(P[0][2]) - it->second.z / it->second.n;
                have_dir = true;
            } else if (c.parent_bone >= 0) {
                // 单片裙（同预设链 < 3 条）：父躯干骨头部 -> 本链静止自由节点（1..N-1）均值的水平外法线
                const float* B = sk.bones[static_cast<size_t>(c.parent_bone)].rest;
                double mx = 0, mz = 0;
                for (uint32_t i = 1; i < N; ++i) {
                    mx += static_cast<double>(P[i][0]);
                    mz += static_cast<double>(P[i][2]);
                }
                dx = mx / (N - 1) - static_cast<double>(B[3]);
                dz = mz / (N - 1) - static_cast<double>(B[11]);
                have_dir = true;
            }
            const double h = std::sqrt(dx * dx + dz * dz);
            if (have_dir && h > 1.0e-4) {
                radial = {to_f32(dx / h), 0.0f, to_f32(dz / h)};
                has_radial = true;
            }
        }
        compute_chain_rest(Mp, P, rest, has_radial ? &radial : nullptr);
        frames[mi] = rest.frames;
        m.has_radial[mi] = has_radial ? 1u : 0u;  // 资产读入要用同一滚转方向复现节点帧
        m.rest_theta0[mi] = rest.theta0;
        m.rest_theta1[mi] = rest.theta1;
        m.radial[mi] = radial;
        nodes_n[mi] = N;

        // 曲线采样
        std::vector<float> seg(N - 1);
        for (uint32_t i = 1; i < N; ++i) seg[i - 1] = rest.L[i];
        std::vector<float> cv[kNodeCurves];
        for (uint32_t k = 0; k < kNodeCurves; ++k) {
            cv[k].assign(N, 0.0f);
            Error e;
            if (!sample_curve(pr.curves[k], N, by_arc ? seg.data() : nullptr, cv[k].data(), e)) {
                fail(err, e.code, OBJ_CHAIN, isc);
                return false;
            }
        }

        for (uint32_t k = 0; k < N && k < c.node_radius.size(); ++k)
            if (c.node_radius[k] >= 0.0f) cv[CURVE_COLLISION_RADIUS][k] = c.node_radius[k];  // 宿主覆盖 / 外扩截断
        if (!c.node_radius_margin_expanded && pr.collision_margin > 0.0f)
            for (uint32_t k = 0; k < N; ++k)
                cv[CURVE_COLLISION_RADIUS][k] =
                    to_f32(static_cast<double>(cv[CURVE_COLLISION_RADIUS][k]) + static_cast<double>(pr.collision_margin));

        {
            ExtChainInfo& ci = ec.chains[mi];
            ci.model_chain = mi;
            ci.src_chain = sc;
            ci.node_count = N;
            ci.preset = &pr;
            ci.seg = seg;
            ci.rest_pos = P;
            ci.parent_rest = Mp;
            ci.rest = &rests[mi];
            ci.node_radius = cv[CURVE_COLLISION_RADIUS];
            ci.has_radial = has_radial;
            ci.has_terminal = has_term;  // X12 TERMINAL_BONE 校验
        }

        cd.collision_mode = c.collision_enabled ? static_cast<uint8_t>(pr.chain.collision_mode) : 0u;  // 单链关闭碰撞时强制 0
        if (opt.profile_version == MIYURA_PROFILE_VERSION_2) {  // 档案 2：每链 retention_k 须为 1..256
            if (pr.chain.retention_k < 1u || pr.chain.retention_k > 256u)
                return fail(err, CODE_OUT_OF_RANGE, OBJ_CHAIN, isc);
            if (m.retention_k.size() != M) m.retention_k.assign(M, 0u);
            m.retention_k[mi] = pr.chain.retention_k;
        }
        cd.compute_mode = static_cast<uint8_t>(pr.chain.compute_mode);               // 缺省 0（AUTO）
        cd.first_pass_priority = static_cast<uint8_t>(pr.chain.first_pass_priority);  // 缺省 1
        {  // 方向力方向：预设为宿主轴系的链父变换局部方向，轴映射后单位化；全 0 = 无方向力
            const float* u = pr.chain.df_dir;
            if (u[0] != 0.0f || u[1] != 0.0f || u[2] != 0.0f) {
                double v[3] = {u[0], u[1], u[2]}, o[3];
                convert_dir_d(st.conv, v, o);
                const double l = std::sqrt(o[0] * o[0] + o[1] * o[1] + o[2] * o[2]);
                if (!(l > 1e-12)) return fail(err, CODE_OUT_OF_RANGE, OBJ_CHAIN, isc);
                cd.directional_force_dir_local = {static_cast<float>(o[0] / l), static_cast<float>(o[1] / l),
                                                  static_cast<float>(o[2] / l)};
            }
        }
        cd.stage_a_refresh_matrices = 0;
        cd.has_terminal_bone = has_term ? 1 : 0;
        cd.node_count = N;
        cd.target_chain_index = -1;
        cd.root_radius = cv[CURVE_COLLISION_RADIUS][0];
        if (has_term) cd.terminal_length = static_cast<float>(sk.bones[c.bones.back()].length);
        cd.local_root_offset = {rest.t_local[0], rest.t_local[1], rest.t_local[2]};
        cd.base_root_rotation = {rest.base_rot[0], rest.base_rot[1], rest.base_rot[2]};
        cd.gravity = pr.chain.gravity;
        cd.stiffness = pr.chain.stiffness;
        cd.wind_coeff = pr.chain.wind_coeff;
        cd.chain_friction = pr.chain.chain_friction;
        cd.air_resistance = pr.chain.air_resistance;
        cd.wetness = pr.chain.wetness;
        cd.move_cancel = pr.chain.move_cancel;
        m.chains[mi] = cd;

        // 铰链曲率缩放（参数全部来自预设的 hinge_curvature；缺省不缩放）：收得较紧的预设（半宽 <= apply_max_halfwidth）
        // 按节长缩放成恒定最大曲率，每节半宽 = 预设半宽 * 节长 / ref_length，截到 [min_halfwidth, max_halfwidth]；
        // 整链合计 < chain_min_total 时按比例放大（单节封顶 node_cap）。short_chain 命中的短链按固定值，不缩放。
        std::vector<float> hw(N, -1.0f);
        const HingeCurvature& hc = pr.hinge_curvature;
        if (hc.present) {
            const double ref_len = decimal_double(hc.ref_length), w_apply = decimal_double(hc.apply_max_halfwidth);
            const double w_lo = decimal_double(hc.min_halfwidth), w_hi = decimal_double(hc.max_halfwidth);
            const double total_min = decimal_double(hc.chain_min_total), cap = decimal_double(hc.node_cap);
            const bool short_chain = hc.short_chain.present && N <= hc.short_chain.max_nodes;
            double sum = 0;
            for (uint32_t i = 1; i < N; ++i) {
                const double w = 0.25 * ((static_cast<double>(cv[CURVE_HINGE_MAX_0][i]) - cv[CURVE_HINGE_MIN_0][i]) +
                                         (static_cast<double>(cv[CURVE_HINGE_MAX_1][i]) - cv[CURVE_HINGE_MIN_1][i]));
                if (short_chain) hw[i] = i == 1 ? hc.short_chain.first : hc.short_chain.rest;
                else if (w <= w_apply)
                    hw[i] = to_f32(std::min(w_hi, std::max(w_lo, w * static_cast<double>(rest.L[i]) / ref_len)));
                if (hw[i] >= 0.0f) sum += hw[i];
            }
            if (!short_chain && sum > 0.0 && sum < total_min)
                for (uint32_t i = 1; i < N; ++i)
                    if (hw[i] >= 0.0f) hw[i] = to_f32(std::min(cap, (static_cast<double>(hw[i]) * total_min) / sum));
            // 静止卷曲保护：限定链末梢 i >= (N > 7 ? N - 6 : 1) 且静止折角 [min_angle, 0.79] rad
            if (!short_chain && hc.curl_protect.present) {
                const double cp_r = decimal_double(hc.curl_protect.ratio);
                const double cp_lo = decimal_double(hc.curl_protect.min_halfwidth);
                const double cp_hi = decimal_double(hc.curl_protect.max_halfwidth);
                const uint32_t distal_start = N > 7u ? N - 6u : 1u;
                constexpr float kCurlMaxAngle = 0.79f;
                for (uint32_t i = distal_start; i < N; ++i) {
                    const float bend = rest_bend_angle(rest.r_rest[i]);
                    if (bend >= hc.curl_protect.min_angle && bend <= kCurlMaxAngle)
                        hw[i] = to_f32(std::min(cp_hi, std::max(cp_lo, cp_r * static_cast<double>(bend))));
                }
            }
        }
        auto& nv = m.nodes[mi];
        nv.assign(N - 1, MiyuraNodeDesc());
        for (uint32_t i = 1; i < N; ++i) {
            MiyuraNodeDesc& nd = nv[i - 1];
            nd.struct_size = sizeof(MiyuraNodeDesc);
            nd.rest_length = rest.L[i];
            nd.collision_radius = cv[CURVE_COLLISION_RADIUS][i];
            nd.weight = cv[CURVE_WEIGHT][i];
            nd.inertia_cancel = cv[CURVE_INERTIA_CANCEL][i];
            nd.rest_local_target = {rest.r_rest[i][0], rest.r_rest[i][1], rest.r_rest[i][2]};
            nd.directional_force_mag = cv[CURVE_DIRECTIONAL_FORCE_MAG][i];
            nd.directional_force_scale = cv[CURVE_DIRECTIONAL_FORCE_SCALE][i];
            nd.hinge_min[0] = cv[CURVE_HINGE_MIN_0][i];
            nd.hinge_min[1] = cv[CURVE_HINGE_MIN_1][i];
            nd.hinge_max[0] = cv[CURVE_HINGE_MAX_0][i];
            nd.hinge_max[1] = cv[CURVE_HINGE_MAX_1][i];
            if (hw[i] >= 0.0f) {
                nd.hinge_min[0] = nd.hinge_min[1] = -hw[i];
                nd.hinge_max[0] = nd.hinge_max[1] = hw[i];
            }
            if (has_radial) {  // 径向非对称：theta1（绕局部 Z）正 = 向外，theta0 = 切向
                nd.hinge_min[0] = -pr.hinge_radial.tangent;
                nd.hinge_max[0] = pr.hinge_radial.tangent;
                nd.hinge_min[1] = -pr.hinge_radial.inward;
                nd.hinge_max[1] = pr.hinge_radial.outward;
            }
            nd.rotation_axis_order = MIYURA_AXIS_ORDER_ZY;
            const float ang[2] = {rest.theta0[i], rest.theta1[i]};
            {  // 以静止角为中心
                constexpr double kPiD = 3.14159;  // 略小于 pi，避免舍入越界
                for (int a = 0; a < 2; ++a) {
                    nd.hinge_min[a] = to_f32(std::max(-kPiD, static_cast<double>(ang[a]) + nd.hinge_min[a]));
                    nd.hinge_max[a] = to_f32(std::min(kPiD, static_cast<double>(ang[a]) + nd.hinge_max[a]));
                }
            }
            for (int a = 0; a < 2; ++a)
                if (ang[a] < nd.hinge_min[a] || ang[a] > nd.hinge_max[a]) {
                    HingeViol hv{sc, i, static_cast<uint32_t>(a), ang[a], nd.hinge_min[a], nd.hinge_max[a], 0};
                    if (expand) {
                        if (ang[a] < nd.hinge_min[a]) nd.hinge_min[a] = ang[a];
                        if (ang[a] > nd.hinge_max[a]) nd.hinge_max[a] = ang[a];
                        hv.widened = 1;
                    }
                    m.hinge.push_back(hv);
                }
        }

        if (st.sel_valid && sc < st.sel.size())
            for (const SelEntry& e : st.sel[sc].entries)
                if (e.status == MIYURA_RIG_SEL_KEPT && st.prims[e.collider].secondary) {  // 二级层
                    kept_sec[mi].push_back(e.collider);
                    kept_sec_r[mi].push_back(e.radius_override);
                } else if (e.status == MIYURA_RIG_SEL_KEPT) {
                    kept[mi].push_back(e.collider);
                    kept_r[mi].push_back(e.radius_override);
                    const uint32_t mn = (!auto_root_exit && e.root_exit == 2u) ? 0u : e.min_node;  // [P3] 关闭时还原闭合裙环的抬升
                    m.min_node[mi].push_back(static_cast<uint8_t>(std::min<uint32_t>(mn, N - 1)));
                    m.ref_flags[mi].push_back(auto_root_exit && e.root_exit ? static_cast<uint8_t>(MIYURA_COLLIDER_REF_FLAG_ROOT_EXIT) : 0u);
                    uint64_t nm = 0;
                    if (!c.bones.empty() && !st.ov.node_mask.empty()) {
                        auto it = st.ov.node_mask.find({c.bones.front(), e.collider});
                        if (it != st.ov.node_mask.end()) nm = it->second;
                    }
                    m.node_mask[mi].push_back(nm);
                }

        m.model_bones[mi].assign(c.bones.begin(), c.bones.end());
        m.tail_node[mi] = c.tail_node ? 1u : 0u;
        Layout ly{};
        ly.src_chain = sc;
        ly.node_count = N;
        ly.first_flat_node = flat;
        ly.first_rest_pose = rest_base;
        ly.external_index = pm >= 0 ? -1 : static_cast<int32_t>(ext_count++);
        ly.terminal_index = has_term ? static_cast<int32_t>(term_count++) : -1;
        ly.first_out_slot = out_slots;
        ly.out_slot_count = static_cast<uint32_t>(c.bones.size());
        m.layout.push_back(ly);
        for (uint32_t i = 1; i < N; ++i)
            for (int k = 0; k < 3; ++k) m.rest_poses.push_back(rest.q_local[i][k]);
        flat += N;
        rest_base += N - 1;
        out_slots += ly.out_slot_count;
    }
    m.total_nodes = flat;
    m.total_terminals = term_count;
    for (uint32_t mi = 0; mi < M; ++mi)
        if (has_child[mi]) m.chains[mi].stage_a_refresh_matrices = 1;

    // 写入目标链；自动设置的目标做静姿零穿插门禁：本链任一非根节点与目标链任一非根节点静距 < 半径和则跳过
    m.target_src.assign(M, -1);
    m.target_gated.assign(M, 0u);
    if (any_target)
        for (uint32_t mi = 0; mi < M; ++mi) {
            const uint32_t sc = m.src_of_model[mi];
            if (tgt_src[sc] < 0) continue;
            const uint32_t ti = static_cast<uint32_t>(m.model_of_src[static_cast<size_t>(tgt_src[sc])]);
            if (tgt_gate[sc]) {
                const std::vector<Vec3f>& Pa = ec.chains[mi].rest_pos;
                const std::vector<Vec3f>& Pb = ec.chains[ti].rest_pos;
                bool hit = false;
                for (size_t i = 1; i < Pa.size() && !hit; ++i)
                    for (size_t j = 1; j < Pb.size() && !hit; ++j) {
                        double q = 0.0;
                        for (int k = 0; k < 3; ++k) {
                            const double d = static_cast<double>(Pa[i][k]) - static_cast<double>(Pb[j][k]);
                            q += d * d;
                        }
                        const double R = static_cast<double>(m.nodes[mi][i - 1].collision_radius) +
                                         static_cast<double>(m.nodes[ti][j - 1].collision_radius);
                        hit = q < R * R;
                    }
                if (hit) {
                    m.target_gated[mi] = 1u;
                    continue;
                }
            }
            m.chains[mi].target_chain_index = static_cast<int32_t>(ti);
            m.target_src[mi] = tgt_src[sc];
        }

    // 同伴引用：按根骨解析，校验后按节点序写入 m.comp（节点描述在指针挂接时指向它）
    m.comp.assign(M, std::vector<MiyuraCompanionRef>());
    if (!st.ov.companions.empty()) {
        std::vector<std::vector<uint32_t>> per_node_count(M);
        size_t total = 0;
        for (const auto& kv : st.ov.companions) {
            const auto it = src_of_root.find(kv.first.first);
            if (it == src_of_root.end()) continue;  // 根骨已不是链根：该设置随链消失
            const uint32_t sc = it->second;
            const int32_t isc = static_cast<int32_t>(sc);
            const int32_t mi = m.model_of_src[sc];
            const uint32_t node = kv.first.second;
            if (mi < 0) return fail(err, CODE_BAD_CHAIN_REF, OBJ_CHAIN, isc);
            if (node < 1u || node >= nodes_n[static_cast<size_t>(mi)] || kv.second.size() > 16u)
                return fail(err, CODE_BAD_CHAIN_REF, OBJ_NODE, isc, static_cast<int32_t>(node));
            for (const auto& r : kv.second) {
                const auto jt = src_of_root.find(r.first);
                const int32_t tm = jt == src_of_root.end() ? -1 : m.model_of_src[jt->second];
                if (tm < 0 || tm == mi || r.second < 1u || r.second >= nodes_n[static_cast<size_t>(tm)])
                    return fail(err, CODE_BAD_CHAIN_REF, OBJ_NODE, isc, static_cast<int32_t>(node));
            }
            total += kv.second.size();
            if (total > 4096u) return fail(err, CODE_BAD_CHAIN_REF, OBJ_MODEL, -1);
        }
        // 写入：每链按节点升序（map 的键序即根骨、节点升序；同链各节点连续）
        for (uint32_t mi = 0; mi < M; ++mi) {
            const uint32_t root = st.chains[m.src_of_model[mi]].bones.front();
            for (auto it = st.ov.companions.lower_bound({root, 0u}); it != st.ov.companions.end() && it->first.first == root; ++it) {
                MiyuraNodeDesc& nd = m.nodes[mi][it->first.second - 1];
                nd.companion_count = static_cast<uint32_t>(it->second.size());
                for (const auto& r : it->second) {
                    MiyuraCompanionRef cr{};
                    cr.chain_index = static_cast<uint32_t>(m.model_of_src[src_of_root[r.first]]);
                    cr.node_index = r.second;
                    m.comp[mi].push_back(cr);
                }
            }
        }
    }

    // 扩展（4.11）：启用集合（显式启用，或有链 / 实例级设置使其非中性）；其贡献骨骼并入碰撞骨表
    const ExtRegistry& reg = opt.registry ? *opt.registry : default_registry();
    ec.st = &st;
    ec.reg = &reg;
    ec.inst = &st.ext_inst;
    ec.by_arc = by_arc;
    ec.build_flags = opt.flags;  // AUTO_X4_SECTION
    ec.total_nonroot = flat - M;
    const bool pmx_strict_x9 = (opt.flags & MIYURA_RIG_BUILD_PMX_STRICT_X9_MASK) != 0;
    if (!(opt.flags & MIYURA_RIG_BUILD_DISABLE_AUTO_X9))
        x9_auto_configure(st, m, ec, pmx_strict_x9, opt.flags);  // 头发 / 飘带与裙摆的 X9 自动配置（用户显式配置优先）
    x7_auto_radial(ec);  // hinge_radial -> X7 v1（仅对称 / 近对称链；skirt 56:1 不生成）
    // C3 稳定域筛查与钳位：须在启用集合推导之前（钳位可能令 X1 启用），且在 X1 / X9 自动值就绪之后
    c3_screen(m, ec, opt.c3_screen_h, (opt.flags & MIYURA_RIG_BUILD_C3_REPORT_ONLY) != 0);
    // 1.1：构建位 1024 / 2048 在默认标志与自动 X9（C4 / C5）之后按位或到全部链，只追加不覆盖
    {
        uint32_t add = 0u;
        if (opt.flags & MIYURA_RIG_BUILD_HINGE_YIELD) add |= MIYURA_CHAIN_FLAG_HINGE_YIELD;
        if (opt.flags & MIYURA_RIG_BUILD_SEG_CAPSULE_DIMLESS) add |= MIYURA_CHAIN_FLAG_SEG_CAPSULE_DIMLESS;
        if (opt.flags & MIYURA_RIG_BUILD_GROUND_FINAL_CLAMP) add |= MIYURA_CHAIN_FLAG_GROUND_FINAL_CLAMP;
        // 预设 build_hinge_yield = 0 的链不叠 HINGE_YIELD（其余位照常）
        if (add)
            for (uint32_t mi = 0; mi < M; ++mi) {
                const int32_t pi = st.chains[m.src_of_model[mi]].preset_index;
                const bool no_hy = pi >= 0 && static_cast<size_t>(pi) < presets.presets.size() &&
                                   !presets.presets[static_cast<size_t>(pi)].build_hinge_yield;
                m.chain_flags[mi] |= no_hy ? (add & ~MIYURA_CHAIN_FLAG_HINGE_YIELD) : add;
            }
    }
    std::vector<const ExtDesc*> enabled;
    ext_enabled_set(ec, enabled);

    // 碰撞骨表：模型骨骼 ∪ 扩展贡献骨骼，去重、升序、0 起连续 id（与核心 Model::bones 的并集一致）
    std::set<uint32_t> cb;
    for (uint32_t mi = 0; mi < M; ++mi)
        for (const std::vector<uint32_t>* kv : {&kept[mi], &kept_sec[mi]})
            for (uint32_t pi : *kv) {
                const Prim& p = st.prims[pi];
                cb.insert(p.bone_a);
                if (p.bone_b != kNoBone) cb.insert(p.bone_b);
            }
    for (const ExtDesc* d : enabled) {
        if (!d->contributed_bones) continue;
        std::vector<uint32_t> extra;
        d->contributed_bones(ec, extra);
        for (uint32_t b : extra) {
            if (b >= sk.bones.size()) return fail(err, CODE_BAD_BONE_INDEX, OBJ_MODEL, -1);
            cb.insert(b);
        }
    }
    if (cb.size() > kMaxCollisionBones) return fail(err, CODE_TOO_MANY_COLLISION_BONES, OBJ_MODEL, -1);
    m.collision_bones.assign(cb.begin(), cb.end());
    auto bone_id = [&](uint32_t b) {
        return static_cast<uint32_t>(std::lower_bound(m.collision_bones.begin(), m.collision_bones.end(), b) -
                                     m.collision_bones.begin());
    };
    ec.collision_bones = &m.collision_bones;
    for (const ExtDesc* d : enabled) {
        BuiltModel::ExtBlockOut blk;
        blk.id = d->id;
        blk.version = d->version;
        Error e;
        if (!d->assemble(ec, blk.bytes, e)) {
            if (e.code == CODE_NONE) e.code = CODE_CORE_REJECTED;
            err = e;
            err.ext_id = d->id;
            err.ext_key = d->key;
            return false;
        }
        if (d->block_version) blk.version = d->block_version(blk.bytes.data(), blk.bytes.size());
        m.ext_blocks.push_back(std::move(blk));
    }
    m.reg = &reg;
    for (const BuiltModel::ExtBlockOut& b : m.ext_blocks) {
        MiyuraExtensionSelection es{};
        es.struct_size = sizeof(MiyuraExtensionSelection);
        es.extension_id = b.id;
        es.version = b.version;
        es.params_bytes = static_cast<uint32_t>(b.bytes.size());
        es.params = b.bytes.data();
        m.ext_sel.push_back(es);
    }
    for (uint32_t mi = 0; mi < M; ++mi) {
        for (size_t j = 0; j < kept[mi].size(); ++j) {
            const Prim& p = st.prims[kept[mi][j]];
            MiyuraStaticCollider sc{};
            sc.type = p.shape;
            sc.bone_id_a = bone_id(p.bone_a);
            sc.bone_id_b = p.bone_b != kNoBone ? bone_id(p.bone_b) : MIYURA_BONE_ID_NONE;
            sc.radius = (kept_r[mi][j] >= 0.0f) ? kept_r[mi][j] : p.radius;
            sc.point_a = {p.a[0], p.a[1], p.a[2]};
            sc.point_b = {p.b[0], p.b[1], p.b[2]};
            m.prim[mi].push_back(sc);
        }
        m.chains[mi].primary_collider_count = static_cast<uint32_t>(m.prim[mi].size());
        for (size_t j = 0; j < kept_sec[mi].size(); ++j) {
            const Prim& p = st.prims[kept_sec[mi][j]];
            MiyuraStaticCollider sc{};
            sc.type = p.shape;
            sc.bone_id_a = bone_id(p.bone_a);
            sc.bone_id_b = p.bone_b != kNoBone ? bone_id(p.bone_b) : MIYURA_BONE_ID_NONE;
            sc.radius = (kept_sec_r[mi][j] >= 0.0f) ? kept_sec_r[mi][j] : p.radius;
            sc.point_a = {p.a[0], p.a[1], p.a[2]};
            sc.point_b = {p.b[0], p.b[1], p.b[2]};
            m.sec[mi].push_back(sc);
        }
        m.chains[mi].secondary_env_collider_count = static_cast<uint32_t>(m.sec[mi].size());
    }

    // 五点朝向参考：显式设置优先，预设 auto_orient_ref 补齐；local_correction 按静止姿态反算
    if (!assign_orient_refs(st, presets, frames, m, err)) return false;

    build_out_slots(sk, frames, m);

    // 指针挂接
    for (uint32_t mi = 0; mi < M; ++mi) {
        m.chains[mi].nodes = m.nodes[mi].data();
        m.chains[mi].primary_colliders = m.prim[mi].empty() ? nullptr : m.prim[mi].data();
        m.chains[mi].secondary_env_colliders = m.sec[mi].empty() ? nullptr : m.sec[mi].data();
    }
    link_companions(m);
    m.chains_ex.reserve(M);
    sync_core_desc(m);
    out = std::move(m);
    // vector 的缓冲在移动后保持不变，但 desc.chains 指向旧对象的缓冲 —— 对象整体移动后缓冲地址不变，仍然有效
    return true;
}

// 内部交给核心的是 176 字节的 MiyuraChainDescEx（desc_ex，含 C1 min_node 与 C2 ZERO_INJECT）；
// 对外 get_model 返回纯 152 字节连续数组（desc -> m.chains），get_model_ex 返回强类型 const MiyuraChainDescEx*（m.chains_ex）。
// 每次交给核心前由它刷新 chains_ex 并同步 desc / desc_ex 指针（拷贝后的模型也成立）。链数不变时不分配。
void link_companions(BuiltModel& m) {
    for (size_t mi = 0; mi < m.nodes.size(); ++mi) {
        size_t at = 0;
        for (MiyuraNodeDesc& nd : m.nodes[mi]) {
            nd.companions = nd.companion_count && mi < m.comp.size() ? m.comp[mi].data() + at : nullptr;
            at += nd.companion_count;
        }
    }
}

void sync_core_desc(const BuiltModel& m) {
    const size_t M = m.chains.size();
    if (m.chains_ex.size() != M) m.chains_ex.resize(M);
    for (size_t mi = 0; mi < M; ++mi) {
        MiyuraChainDescEx nx{};
        nx.base = m.chains[mi];
        nx.base.struct_size = sizeof(MiyuraChainDescEx);
        const std::vector<uint8_t>* mn = mi < m.min_node.size() ? &m.min_node[mi] : nullptr;
        bool any = false;
        if (mn && mn->size() == nx.base.primary_collider_count)
            for (uint8_t v : *mn) any = any || v != 0;
        nx.primary_collider_min_node = any ? mn->data() : nullptr;
        nx.flags = mi < m.chain_flags.size() ? m.chain_flags[mi]
                                             : (MIYURA_CHAIN_FLAG_ZERO_INJECT | MIYURA_CHAIN_FLAG_PASSIVE_STIFF);
        // 资产透传的 ref_flags / retention_k（直接构建时两数组为空 = 全 0，字节与改动前相同）
        const std::vector<uint8_t>* rf = mi < m.ref_flags.size() ? &m.ref_flags[mi] : nullptr;
        bool any_rf = false;
        if (rf && rf->size() == nx.base.primary_collider_count)
            for (uint8_t v : *rf) any_rf = any_rf || v != 0;
        nx.primary_collider_ref_flags = any_rf ? rf->data() : nullptr;
        // 节点排除掩码（全 0 = 空指针，与改动前逐字节相同）
        const std::vector<uint64_t>* nm = mi < m.node_mask.size() ? &m.node_mask[mi] : nullptr;
        bool any_nm = false;
        if (nm && nm->size() == nx.base.primary_collider_count)
            for (uint64_t v : *nm) any_nm = any_nm || v != 0;
        nx.primary_collider_node_exclude_mask = any_nm ? nm->data() : nullptr;
        nx.retention_k = mi < m.retention_k.size() ? m.retention_k[mi] : 0u;
        if (std::memcmp(&m.chains_ex[mi], &nx, sizeof nx) != 0) m.chains_ex[mi] = nx;
    }
    const MiyuraChainDesc* base_ptr = M ? m.chains.data() : nullptr;
    const MiyuraChainDesc* ex_ptr = M ? reinterpret_cast<const MiyuraChainDesc*>(m.chains_ex.data()) : nullptr;
    if (m.desc.struct_size != sizeof(MiyuraModelDesc) || m.desc.chain_count != static_cast<uint32_t>(M) || m.desc.chains != base_ptr) {
        m.desc.struct_size = sizeof(MiyuraModelDesc);
        m.desc.chain_count = static_cast<uint32_t>(M);
        m.desc.chains = base_ptr;
    }
    if (m.desc_ex.struct_size != sizeof(MiyuraModelDesc) || m.desc_ex.chain_count != static_cast<uint32_t>(M) ||
        m.desc_ex.chains != ex_ptr) {
        m.desc_ex.struct_size = sizeof(MiyuraModelDesc);
        m.desc_ex.chain_count = static_cast<uint32_t>(M);
        m.desc_ex.chains = ex_ptr;
    }
}

void fill_core_config(const BuiltModel& m, uint32_t run_mode, const MiyuraTimeAdapterConfig& ta, MiyuraInstanceConfig& cfg) {
    sync_core_desc(m);
    cfg = MiyuraInstanceConfig();
    cfg.struct_size = sizeof(MiyuraInstanceConfig);
    cfg.profile_version = m.profile_version;  // 直接构建恒为档案 1；资产模式透传资产记录的档案
    cfg.run_mode = run_mode;
    cfg.model = &m.desc_ex;
    cfg.extension_count = static_cast<uint32_t>(m.ext_sel.size());
    cfg.extensions = m.ext_sel.empty() ? nullptr : m.ext_sel.data();
    cfg.time_adapter = ta;
}

namespace {

// 核心链级 / 节点级 field_code -> 预设 JSON 里的字段（能对应时）
const char* chain_field_json(uint32_t fc) {
    switch (fc) {
        case MIYURA_FIELD_CHAIN_GRAVITY: return "gravity";
        case MIYURA_FIELD_CHAIN_STIFFNESS: return "stiffness";
        case MIYURA_FIELD_CHAIN_WIND_COEFF: return "wind_coeff";
        case MIYURA_FIELD_CHAIN_FRICTION: return "chain_friction";
        case MIYURA_FIELD_CHAIN_AIR_RESISTANCE: return "air_resistance";
        case MIYURA_FIELD_CHAIN_WETNESS: return "wetness";
        case MIYURA_FIELD_CHAIN_MOVE_CANCEL: return "move_cancel";
        case MIYURA_FIELD_CHAIN_COLLISION_MODE: return "collision_mode";
        default: return nullptr;
    }
}

const char* node_field_json(uint32_t fc) {
    switch (fc) {
        case MIYURA_FIELD_NODE_COLLISION_RADIUS: return "collision_radius";
        case MIYURA_FIELD_NODE_WEIGHT: return "weight";
        case MIYURA_FIELD_NODE_INERTIA_CANCEL: return "inertia_cancel";
        case MIYURA_FIELD_NODE_HINGE_MIN: return "hinge_min";
        case MIYURA_FIELD_NODE_HINGE_MAX: return "hinge_max";
        case MIYURA_FIELD_NODE_DIRECTIONAL_FORCE_MAG: return "directional_force_mag";
        case MIYURA_FIELD_NODE_DIRECTIONAL_FORCE_SCALE: return "directional_force_scale";
        default: return nullptr;
    }
}

}  // namespace

bool validate_with_core(const ModelState& st, const BuiltModel& m, Error& err, int32_t* core_status_out,
                        const PresetSet* presets) {
    MiyuraTimeAdapterConfig ta{};
    ta.struct_size = sizeof(MiyuraTimeAdapterConfig);
    ta.policy = MIYURA_TIME_POLICY_MANUAL_ONLY;
    MiyuraInstanceConfig cfg;
    fill_core_config(m, MIYURA_RUN_MODE_REFERENCE, ta, cfg);
    MiyuraErrorDetail det{};
    det.struct_size = sizeof(MiyuraErrorDetail);
    MiyuraStatus s = miyura_validate_config(&cfg, &det);
    if (core_status_out) *core_status_out = s;
    if (s == MIYURA_OK) return true;

    err = Error();
    err.code = CODE_CORE_REJECTED;
    err.core_status = s;
    err.field_code = det.field_code;
    err.element_index = det.element_index;
    err.object_kind = OBJ_MODEL;

    const bool chain_ok = det.chain_index >= 0 && static_cast<size_t>(det.chain_index) < m.src_of_model.size();
    const ChainTopo* ct = nullptr;
    if (chain_ok) {
        const uint32_t src = m.src_of_model[static_cast<size_t>(det.chain_index)];
        ct = &st.chains[src];
        err.chain_index = static_cast<int32_t>(src);
        err.object_index = err.chain_index;
        err.object_kind = OBJ_CHAIN;
        if (det.node_index >= 1) {
            err.node_index = det.node_index;
            err.object_kind = OBJ_NODE;
        }
        const size_t bi = det.node_index >= 1 ? std::min<size_t>(static_cast<size_t>(det.node_index), ct->bones.size() - 1) : 0;
        err.bone_index = static_cast<int32_t>(ct->bones[bi]);
        err.bone_name = st.skel.bones[ct->bones[bi]].name;
        err.preset_index = ct->preset_index;
        if (presets && ct->preset_index >= 0 && static_cast<size_t>(ct->preset_index) < presets->presets.size())
            err.preset_name = presets->presets[static_cast<size_t>(ct->preset_index)].name;
    }

    // JSON 路径（指向已载入预设里对应字段；扩展块级错误无字段时只到扩展键）
    std::string pre;
    if (err.preset_index >= 0) {
        pointer_append(pre, "presets");
        pointer_append(pre, std::to_string(err.preset_index));
    }
    const uint32_t hi = det.field_code >> 16;
    const uint32_t lo = det.field_code & 0xFFFFu;
    if (hi >= 1 && hi < 0x8000u && m.reg) {
        // 官方扩展内部字段 (id << 16) | local
        err.ext_id = hi;
        err.object_kind = chain_ok ? err.object_kind : OBJ_MODEL;
        if (const ExtDesc* d = m.reg->find_id(hi)) {
            err.ext_key = d->key;
            const int32_t fi = (lo == MIYURA_FIELD_EXT_LOCAL_TOPOLOGY_DIFF || !d->field_of_local) ? -1 : d->field_of_local(lo);
            std::string path = pre;
            if (fi >= 0 && static_cast<uint32_t>(fi) < d->field_count) {
                err.field_name = d->fields[fi].name;
                if (d->fields[fi].kind == ExtFieldKind::Instance) {
                    path.clear();
                    pointer_append(path, "extension_params");  // 实例级字段不在预设里
                } else {
                    pointer_append(path, "extensions");
                }
                pointer_append(path, d->key);
                pointer_append(path, d->fields[fi].name);
            } else {
                pointer_append(path, "extensions");
                pointer_append(path, d->key);
            }
            err.path = path;
        }
    } else if (hi == 0 && lo >= 0x0801u && lo <= 0x0809u && det.item_index >= 0 &&
               static_cast<size_t>(det.item_index) < m.ext_blocks.size()) {
        // 扩展条目外层字段（0x08xx）：item_index 为扩展在 extensions[] 里的下标
        const BuiltModel::ExtBlockOut& b = m.ext_blocks[static_cast<size_t>(det.item_index)];
        err.ext_id = b.id;
        if (const ExtDesc* d = m.reg ? m.reg->find_id(b.id) : nullptr) {
            err.ext_key = d->key;
            pointer_append(err.path, "extensions");
            pointer_append(err.path, d->key);
        }
    } else if (chain_ok && !pre.empty()) {
        const char* jf = det.node_index >= 1 ? node_field_json(det.field_code) : chain_field_json(det.field_code);
        if (jf) {
            err.field_name = jf;
            err.path = pre;
            pointer_append(err.path, det.node_index >= 1 ? "nodes" : "chain");
            pointer_append(err.path, jf);
        }
    }
    return false;
}

}  // namespace miyura_rig
