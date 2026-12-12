// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 阶段 F.2 五点朝向参考基组重算。
// 在全部分阶段阶段 E 与单链顺序更新之后调用；只读无缩放矩阵（mat_u / term_u），只写含缩放矩阵（mat_s）。
#include "core/myr_stages.h"

namespace miyura {

namespace {

// 参考目标的本帧最终无缩放矩阵平移列（引言）：节点引用取 mat_u，终端引用取 term_u。
V3 target_pos(const Ctx& x, const NodeRefI& r) {
    const ChainParam& tc = x.m.chains[r.chain];
    const M4& M = r.is_terminal ? x.S.term_u[tc.terminal_index] : x.S.mat_u[tc.flat + r.node];
    return translation(M);
}

}  // namespace

void orient_refs_f2(Ctx& x) {
    const Model& m = x.m;
    for (uint32_t c = 0; c < m.M; ++c) {
        const ChainParam& ch = m.chains[c];
        for (uint32_t i = 1; i < ch.N; ++i) {
            const NodeParam& np = m.node(c, i);
            if (np.orient_enabled != 1) continue;

            const V3 pN = target_pos(x, np.orient[0]);
            const V3 pU = target_pos(x, np.orient[1]);
            const V3 pD = target_pos(x, np.orient[2]);
            const V3 pL = target_pos(x, np.orient[3]);
            const V3 pR = target_pos(x, np.orient[4]);

            // a = p_D − p_U，â = (1.0f / sqrt_f32(q_a)) · a
            const V3 a = sub(pD, pU);
            const float qa = len2(a);
            if (qa <= k::EPS_GEOM) continue;  // 退化，既有矩阵字节不变
            const V3 ah = mul(1.0f / sqrt_f32(qa), a);

            // b = â × (p_R − p_L)
            const V3 v = sub(pR, pL);
            const V3 b = cross(ah, v);
            const float qb = len2(b);
            if (qb <= k::EPS_GEOM) continue;
            const V3 bh = mul(1.0f / sqrt_f32(qb), b);

            // c = b̂ × â
            const V3 cv = cross(bh, ah);
            const float qc = len2(cv);
            if (qc <= k::EPS_GEOM) continue;
            const V3 ch_ = mul(1.0f / sqrt_f32(qc), cv);

            // B 的列 0、1、2、3 依次为 ĉ、b̂、â、p_N，底行 (0, 0, 0, 1)
            M4 B{};
            B.m[0] = ch_.x; B.m[1] = bh.x; B.m[2] = ah.x; B.m[3] = pN.x;
            B.m[4] = ch_.y; B.m[5] = bh.y; B.m[6] = ah.y; B.m[7] = pN.y;
            B.m[8] = ch_.z; B.m[9] = bh.z; B.m[10] = ah.z; B.m[11] = pN.z;
            B.m[12] = 0.0f; B.m[13] = 0.0f; B.m[14] = 0.0f; B.m[15] = 1.0f;

            // M_out = B · M_ref，四行（r = 0..3）一律按 m_{r,c} = (((B_r0 M_0c + B_r1 M_1c) + B_r2 M_2c) + B_r3 M_3c) 求值
            // 底行同样经此式得到，不再直接赋值。
            const M4& R = np.M_ref;
            M4 out{};
            for (int r = 0; r < 4; ++r) {
                for (int k = 0; k < 4; ++k) {
                    const float t0 = B.m[4 * r + 0] * R.m[0 + k];
                    const float t1 = B.m[4 * r + 1] * R.m[4 + k];
                    const float t2 = B.m[4 * r + 2] * R.m[8 + k];
                    const float t3 = B.m[4 * r + 3] * R.m[12 + k];
                    float s = t0 + t1;
                    s = s + t2;
                    out.m[4 * r + k] = s + t3;
                }
            }

            // 施加本链缩放并写回含缩放矩阵
            x.S.mat_s[x.idx(c, i)] = scale_mat(out, x.scale(c));
        }
    }
}

}  // namespace miyura
