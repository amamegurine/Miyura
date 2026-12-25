// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <cmath>
#include <vector>

#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

struct Cape {
    hs::Harness h;
    int32_t behind = -1, beside = -1, touching = -1;  // discovered chain indices
    bool ok = false;

    // A cape of 5 columns, 32 cm wide, on the back at z = -0.24, and three ribbons.
    Cape() {
        hs::HumanOptions o;
        o.twintail = o.ribbons = o.skirt = false;
        hs::Human hu = hs::make_human(o);
        const float down[3] = {0.0f, -1.0f, 0.0f};
        for (int c = 0; c < 5; ++c) {
            const float root[3] = {0.08f * static_cast<float>(c - 2), 1.42f, -0.24f};
            hs::add_chain(hu.rig, "cape_" + std::to_string(c), hu.chest, root, down, 0.08f, 6);
        }
        const float a[3] = {0.04f, 1.38f, -0.30f}, b[3] = {0.22f, 1.38f, -0.24f}, t[3] = {-0.04f, 1.38f, -0.255f};
        const int ra = hs::add_chain(hu.rig, "ribbon_behind", hu.chest, a, down, 0.06f, 5)[0];
        const int rb = hs::add_chain(hu.rig, "ribbon_beside", hu.chest, b, down, 0.06f, 5)[0];
        const int rt = hs::add_chain(hu.rig, "ribbon_touching", hu.chest, t, down, 0.06f, 5)[0];
        CHECK(h.build(hu));
        CHECK(h.make_session());
        const Context& c = h.ctx->c;
        for (size_t i = 0; i < c.chains.size(); ++i) {
            const int bone = static_cast<int>(c.chains[i].bones[0]);
            if (bone == ra) behind = static_cast<int32_t>(i);
            if (bone == rb) beside = static_cast<int32_t>(i);
            if (bone == rt) touching = static_cast<int32_t>(i);
        }
        ok = h.sess != nullptr && behind >= 0 && beside >= 0 && touching >= 0 && c.model.core_sheets.size() == 1u;
        CHECK(ok);
    }
    const MiyuraChainDesc& desc(int32_t chain) const {
        const Context& c = h.ctx->c;
        return c.model.core_chains[static_cast<size_t>(c.chains[static_cast<size_t>(chain)].core_chain_index)];
    }
};

}  // namespace

TEST(open_sheets_guard_the_chains_that_clear_them_at_rest) {
    Cape k;
    if (!k.ok) return;
    CHECK_EQ(k.h.ctx->c.model.core_sheets[0].topology_kind, MIYURA_SHEET_TOPO_OPEN_GRID);
    for (int32_t c : {k.behind, k.beside}) {  // the one beside may still swing in front of the cape
        CHECK((k.desc(c).flags & MIYURA_CHAIN_FLAG_SHEET_GUARD) != 0u);
        CHECK((k.desc(c).flags & MIYURA_CHAIN_FLAG_GUARD_FACING) != 0u);
        CHECK_EQ(k.desc(c).sheet_guard_mask, 1u);
    }
    CHECK((k.desc(k.touching).flags & MIYURA_CHAIN_FLAG_SHEET_GUARD) == 0u);  // it rests on the cape: pushed on the first frame
}

TEST(a_ribbon_does_not_pass_through_the_cape) {
    Cape k;
    if (!k.ok) return;
    const uint32_t nout = k.h.output_count();
    std::vector<float> q(static_cast<size_t>(nout) * 4u), p(static_cast<size_t>(nout) * 3u);
    float crossed = 0.0f, pulled = 0.0f;
    for (int f = 0; f < 180; ++f) {
        // the body swings back and forth, 25 cm at 1.2 Hz: the ribbon is thrown against the cape
        const float z = f < 10 ? 0.0f : 0.25f * std::sin(6.2831853f * 1.2f * static_cast<float>(f - 10) / 60.0f);
        std::vector<float> in = k.h.human.rig.pose();
        for (size_t b = 0; b < in.size() / 16u; ++b) in[b * 16u + 11u] += z;
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        CHECK_EQ(miyura_rig_session_step_online(k.h.sess, in.data(), nullptr, &so, q.data(), p.data(), &k.h.err), MIYURA_RIG_OK);
        uint32_t np = 0, ne = 0;
        CHECK_EQ(miyura_rig_session_get_cloth_debug_mesh(k.h.sess, 0u, nullptr, 0u, &np, nullptr, 0u, &ne), MIYURA_RIG_OK);
        std::vector<MiyuraSheetDebugParticle> cape(np);
        for (MiyuraSheetDebugParticle& c : cape) c.struct_size = sizeof c;
        CHECK_EQ(miyura_rig_session_get_cloth_debug_mesh(k.h.sess, 0u, cape.data(), np, &np, nullptr, 0u, &ne), MIYURA_RIG_OK);
        float xyz[3 * 16];
        uint32_t n = 0;
        CHECK_EQ(miyura_rig_session_get_chain_nodes(k.h.sess, static_cast<uint32_t>(k.behind), xyz, 16u, &n), MIYURA_RIG_OK);
        for (uint32_t i = 1; i < n; ++i) {  // against the cape particle nearest in x and y: the ribbon stays at smaller z
            float best = 1.0e9f, cz = 0.0f;
            for (const MiyuraSheetDebugParticle& c : cape) {
                const float d = std::hypot(c.pos[0] - xyz[3u * i], c.pos[1] - xyz[3u * i + 1u]);
                if (d < best) best = d, cz = c.pos[2];
            }
            crossed = std::max(crossed, xyz[3u * i + 2u] - cz);
        }
        if (f < 10) {
            CHECK_EQ(miyura_rig_session_get_chain_nodes(k.h.sess, static_cast<uint32_t>(k.beside), xyz, 16u, &n), MIYURA_RIG_OK);
            for (uint32_t i = 0; i < n; ++i) pulled = std::max(pulled, std::fabs(xyz[3u * i] - 0.22f));
        }
    }
    std::printf("  ribbon past the cape by at most %.1f mm; the one beside it moved %.1f mm towards it\n",
                static_cast<double>(1000.0f * crossed), static_cast<double>(1000.0f * pulled));
    CHECK(crossed < 0.01f);
    CHECK(pulled < 0.005f);
}

TFW_MAIN()
