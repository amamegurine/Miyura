// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstdint>
#include <vector>

#include "rig_human_synth.h"
#include "tfw.h"
#include "topo/context.h"

using namespace miyura_rig;

namespace {

constexpr float kHalfRho = 0.6125f;

// The synthetic human with a 4 cm wide, 5 x 5 cm ribbon on the back and a skirt.
hs::Human human() {
    hs::HumanOptions o;
    o.twintail = false;
    o.ribbons = false;
    hs::Human h = hs::make_human(o);
    const float root[3] = {0.0f, 1.42f, -0.22f};
    const float down[3] = {0.0f, -1.0f, 0.0f};
    hs::add_chain(h.rig, "ribbon_back", h.chest, root, down, 0.05f, 5, false, 0.02f);
    return h;
}

const MiyuraChainDesc* chain_of(const hs::Harness& h, const std::string& prefix, uint32_t* index = nullptr) {
    const Context& c = h.ctx->c;
    for (size_t i = 0; i < c.chains.size(); ++i)
        if (h.human.rig.names[c.chains[i].bones[0]].rfind(prefix, 0) == 0 && c.chains[i].core_chain_index >= 0) {
            if (index) *index = static_cast<uint32_t>(i);
            return &c.model.core_chains[static_cast<size_t>(c.chains[i].core_chain_index)];
        }
    return nullptr;
}

bool near_rel(float a, float b, float rel) { return std::fabs(a - b) <= rel * std::fabs(b); }

}  // namespace

TEST(a_strip_takes_its_width_from_its_mesh) {
    hs::Harness h;
    CHECK(h.build(human()));
    if (h.status != MIYURA_RIG_OK) return;
    const MiyuraChainDesc* d = chain_of(h, "ribbon_back");
    CHECK(d != nullptr);
    if (!d) return;
    const float area = 0.04f * 0.05f;
    CHECK(near_rel(d->aero_drag, kHalfRho * area * 1.35f, 0.02f));  // silk_chiffon 1.35 / 0.45
    CHECK(near_rel(d->aero_lift, kHalfRho * area * 0.45f, 0.02f));
    CHECK((d->flags & MIYURA_CHAIN_FLAG_AERO_DRAG) != 0u);
}

TEST(a_skirt_column_takes_its_width_from_the_columns_beside_it) {
    hs::Harness h;
    CHECK(h.build(human(), 0u, MIYURA_RIG_BUILD_FLAG_DISABLE_SHEETS));
    if (h.status != MIYURA_RIG_OK) return;
    uint32_t seen = 0;
    const Context& c = h.ctx->c;
    const float width = 2.0f * 0.17f * std::sin(3.14159265f / 12.0f);  // 12 columns on a 17 cm circle
    for (const ChainTopo& t : c.chains) {
        if (t.group_id < 0 || t.core_chain_index < 0) continue;
        ++seen;
        CHECK(near_rel(c.model.core_chains[static_cast<size_t>(t.core_chain_index)].aero_drag, kHalfRho * width * 0.09f * 1.10f, 0.02f));
    }
    CHECK_EQ(seen, 12u);
}

TEST(a_strip_without_a_mesh_uses_the_preset_radius) {
    hs::Human hu = human();
    hu.rig.skin_pos.clear();
    hs::Harness h;
    CHECK(h.build(hu));
    if (h.status != MIYURA_RIG_OK) return;
    const MiyuraChainDesc* d = chain_of(h, "ribbon_back");
    CHECK(d != nullptr);
    if (d) CHECK(near_rel(d->aero_drag, kHalfRho * 0.016f * 0.05f * 1.35f, 0.02f));  // radius_m 0.008
}

TEST(a_ribbon_carried_at_walking_speed_hangs_almost_straight) {
    hs::Harness h;
    CHECK(h.build(human()));
    CHECK(h.make_session());
    uint32_t ci = 0;
    if (!h.sess || !chain_of(h, "ribbon_back", &ci)) return;
    const uint32_t nout = h.output_count();
    std::vector<float> q(static_cast<size_t>(nout) * 4u), p(static_cast<size_t>(nout) * 3u);
    float xyz[3 * 64] = {};
    uint32_t n = 0;
    for (int f = 0; f < 180; ++f) {
        std::vector<float> in = h.human.rig.pose();
        for (size_t b = 0; b < in.size() / 16u; ++b) in[b * 16u + 3u] += static_cast<float>(f) / 60.0f;  // 1 m/s sideways
        MiyuraRigStepOptions so;
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        CHECK_EQ(miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err), MIYURA_RIG_OK);
    }
    CHECK_EQ(miyura_rig_session_get_chain_nodes(h.sess, ci, xyz, 64u, &n), MIYURA_RIG_OK);
    const float dx = xyz[3u * (n - 1u)] - xyz[0], dy = xyz[3u * (n - 1u) + 1u] - xyz[1];
    const float lean = std::atan2(std::fabs(dx), -dy) * 57.29578f;
    CHECK(lean < 2.0f);  // 50 degrees with the coefficient taken as the drag itself
}

TFW_MAIN()
