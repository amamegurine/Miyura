// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

constexpr uint32_t kN = 8u;
constexpr uint32_t kMoving = MIYURA_CHAIN_FLAG_MOVING_BODY;

// A hanging AERO_STRIP chain after 6 s on a body running along +z at `speed` in wind `wind_z`, node positions in the body's
// frame.
std::vector<float> aired(uint32_t flags, float inertia, float follow, float speed, float wind_z) {
    ModelBuilder mb;
    const uint32_t c = mb.add_hanging_chain(kN, 0.06f);
    MiyuraChainDesc& ch = mb.chains[c];
    ch.solver_profile = MIYURA_CHAIN_PROFILE_AERO_STRIP;
    ch.flags = MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_AERO_DRAG | MIYURA_CHAIN_FLAG_WIND |
               MIYURA_CHAIN_FLAG_RELATIVE_DAMPING | flags;
    ch.stiffness_rate = 6.0f;
    ch.damping_rate = 20.0f;
    ch.aero_drag = 0.004f;
    ch.aero_lift = 0.002f;
    ch.wind_response = 1.0f;
    ch.root_linear_inertia_scale = inertia;
    ch.root_angular_inertia_scale = inertia;
    ch.air_follow = follow;
    if (flags & kMoving) {  // the strand solve's material, required with the flag
        ch.stiffness_length = 0.07f;
        ch.air_damping = 2.0f;
    }
    for (MiyuraChainNodeDesc& n : mb.nodes[c]) {
        n.mass = 0.02f;
        n.radius = 0.01f;
    }
    mb.finalize();
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    std::vector<float> out;
    if (!inst) return out;
    OutputBuffer ob(kN);
    float z = 0.0f;
    for (uint32_t f = 0u; f <= 360u; ++f) {
        z = speed * static_cast<float>(f) / 60.0f;
        FrameBuilder fb(1u, 0u);
        fb.roots[0] = mat_translate(0.0f, 0.0f, z);
        fb.has_wind = wind_z != 0.0f;
        fb.wind.flags = MIYURA_WIND_FLAG_ENABLED;
        fb.wind.base_velocity_mps[2] = wind_z;
        fb.in.flags = f == 0u ? MIYURA_FRAME_FLAG_RESET_STATE : 0u;
        fb.in.frame_index = f;
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
    }
    for (uint32_t i = 0u; i < kN; ++i) {
        float p[3];
        ob.node_pos(i, p);
        out.insert(out.end(), {p[0], p[1], p[2] - z});
    }
    miyura_destroy(inst);
    return out;
}

// Largest distance between two node sets, mm.
float apart_mm(const std::vector<float>& a, const std::vector<float>& b) {
    if (a.size() != b.size() || a.empty()) return 1.0e9f;
    float m = 0.0f;
    for (size_t i = 0; i < a.size(); i += 3u) {
        const float x = a[i] - b[i], y = a[i + 1u] - b[i + 1u], z = a[i + 2u] - b[i + 2u];
        m = std::fmax(m, std::sqrt(x * x + y * y + z * z));
    }
    return 1000.0f * m;
}

// One chain and one 3 x 3 sheet, for the descriptor checks.
struct Both {
    ModelBuilder mb;
    std::vector<float> rest;
    MiyuraSheetDesc sd{};
    Both() {
        mb.add_hanging_chain(3u, 0.05f);
        for (uint32_t r = 0; r < 3u; ++r)
            for (uint32_t c = 0; c < 3u; ++c)
                rest.insert(rest.end(), {0.1f * static_cast<float>(c), -0.1f * static_cast<float>(r), 0.0f});
        sd.struct_size = sizeof sd;
        sd.topology_kind = MIYURA_SHEET_TOPO_OPEN_GRID;
        sd.col_count = 3u;
        sd.row_count = 3u;
        sd.xpbd_iterations = 4u;
        sd.ref_frame_slot = -1;
        sd.area_density = 0.2f;
        sd.edge_bend_boost = 1.0f;
        sd.max_speed_mps = 12.0f;
        sd.rest_positions_xyz = rest.data();
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
    }
    MiyuraCreateInfo info() {
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = MIYURA_PROFILE_VERSION_3;
        ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
        ci.model = &mb.desc;
        return ci;
    }
    // Status of creating the model, and the offset of the refused field.
    MiyuraStatus create(uint32_t* offset) {
        const MiyuraCreateInfo ci = info();
        MiyuraErrorInfo e{};
        e.struct_size = sizeof e;
        MiyuraInstance* inst = nullptr;
        const MiyuraStatus st = miyura_create_ex(&ci, &inst, &e);
        *offset = e.field_offset;
        miyura_destroy(inst);
        return st;
    }
    MiyuraDigestSet digests() {
        const MiyuraCreateInfo ci = info();
        MiyuraDigestSet d{};
        d.struct_size = sizeof d;
        CHECK_EQ(miyura_compute_digests(&ci, &d, nullptr), MIYURA_OK);
        return d;
    }
};

}  // namespace

TEST(a_running_chain_meets_the_head_wind_of_its_speed) {
    const std::vector<float> calm = aired(kMoving, 1.0f, 0.0f, 0.0f, 0.0f);
    const std::vector<float> breeze = aired(kMoving, 1.0f, 0.0f, 0.0f, -1.0f), gale = aired(kMoving, 1.0f, 0.0f, 0.0f, -4.0f);
    CHECK(apart_mm(gale, calm) > 20.0f);  // about 120 mm
    for (float inertia : {1.0f, 0.6f, 0.3f}) {
        CHECK(apart_mm(aired(kMoving, inertia, 0.0f, 4.0f, 0.0f), gale) < 0.5f);
        CHECK(apart_mm(aired(kMoving, inertia, 1.0f, 4.0f, 0.0f), calm) < 0.5f);
        CHECK(apart_mm(aired(kMoving, inertia, 0.75f, 4.0f, 0.0f), breeze) < 0.5f);
    }
    // Without the flag the air misses what stage A carried (about 80 and 110 mm)
    const std::vector<float> off = aired(0u, 1.0f, 0.0f, 0.0f, -4.0f);
    for (float inertia : {0.6f, 0.3f}) CHECK(apart_mm(aired(0u, inertia, 0.0f, 4.0f, 0.0f), off) > 20.0f);
}

TEST(air_follow_is_checked) {
    const float nan = tfw::ffrom(0x7fc00000u);
    struct Bad {
        float follow;
        bool flag;
        MiyuraStatus status;
    };
    const Bad bad[] = {{nan, true, MIYURA_ERR_NON_FINITE_INPUT},
                       {1.5f, true, MIYURA_ERR_VALIDATION_FAILED},
                       {-0.1f, true, MIYURA_ERR_VALIDATION_FAILED},
                       {0.5f, false, MIYURA_ERR_VALIDATION_FAILED}};
    uint32_t off = 0u;
    for (const Bad& b : bad) {
        Both chain;
        chain.mb.chains[0].flags |= b.flag ? kMoving : 0u;
        chain.mb.chains[0].stiffness_length = b.flag ? 0.07f : 0.0f;  // the chain has stiffness
        chain.mb.chains[0].air_follow = b.follow;
        CHECK_EQ(chain.create(&off), b.status);
        CHECK_EQ(off, static_cast<uint32_t>(offsetof(MiyuraChainDesc, air_follow)));
        Both sheet;
        sheet.sd.flags = b.flag ? MIYURA_SHEET_FLAG_MOVING_BODY : 0u;
        sheet.sd.air_follow = b.follow;
        CHECK_EQ(sheet.create(&off), b.status);
        CHECK_EQ(off, static_cast<uint32_t>(offsetof(MiyuraSheetDesc, air_follow)));
    }
    Both sheet;
    sheet.sd.reserved0 = 1u;
    CHECK_EQ(sheet.create(&off), MIYURA_ERR_VALIDATION_FAILED);
    CHECK_EQ(off, static_cast<uint32_t>(offsetof(MiyuraSheetDesc, reserved0)));
}

TEST(air_follow_is_a_parameter) {
    for (bool sheet : {false, true}) {
        Both m;
        m.mb.chains[0].flags |= kMoving;
        m.mb.chains[0].stiffness_length = 0.07f;
        m.sd.flags = MIYURA_SHEET_FLAG_MOVING_BODY;
        float& follow = sheet ? m.sd.air_follow : m.mb.chains[0].air_follow;
        follow = 0.2f;
        const MiyuraDigestSet a = m.digests();
        const MiyuraCreateInfo ci = m.info();
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create_ex(&ci, &inst, nullptr), MIYURA_OK);
        follow = 0.7f;
        const MiyuraDigestSet b = m.digests();
        CHECK(std::memcmp(a.params, b.params, sizeof a.params) != 0);
        CHECK(std::memcmp(a.topology, b.topology, sizeof a.topology) == 0);
        CHECK(std::memcmp(a.config, b.config, sizeof a.config) == 0);
        if (inst) CHECK_EQ(miyura_update_params(inst, &m.mb.desc, nullptr, nullptr), MIYURA_OK);
        miyura_destroy(inst);
    }
}

TFW_MAIN()
