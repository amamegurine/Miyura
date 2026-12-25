// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0

#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <functional>
#include <map>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "common/myr_sha256.h"
#include "miyura/miyura.h"
#include "runtime/myr_ext_test.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

// ---- rational rotations (Cayley): c = (1 - t^2) / (1 + t^2), s = 2t / (1 + t^2) ----
void cayley(double t, float* c, float* s) {
    const double d = 1.0 + t * t;
    *c = static_cast<float>((1.0 - t * t) / d);
    *s = static_cast<float>((2.0 * t) / d);
}

Mat4 rot_y_t(double t, float tx, float ty, float tz) {
    Mat4 r = mat_translate(tx, ty, tz);
    float c, s;
    cayley(t, &c, &s);
    r.m[0] = c;
    r.m[2] = s;
    r.m[8] = -s;
    r.m[10] = c;
    return r;
}

// Ring point c of C (C a multiple of 4): quadrant by exact quarter turns, inside the quadrant a rational point.
void ring_point(uint32_t c, uint32_t C, float rad, float* x, float* z) {
    const uint32_t q4 = C / 4u;
    const uint32_t q = c / q4;
    const double u = (static_cast<double>(c % q4) + 0.5) / static_cast<double>(q4);  // (0, 1)
    float cs, sn;
    cayley(u, &cs, &sn);  // angle in (0, pi/2)
    float px = rad * cs, pz = rad * sn;
    for (uint32_t i = 0; i < q; ++i) {  // quarter turn: (x, z) -> (-z, x)
        const float nx = -pz;
        pz = px;
        px = nx;
    }
    *x = px;
    *z = pz;
}

// Piecewise smooth scalar motion in [0, 1]: smoothstep on (a, b), from + - * / only.
double ramp(double k, double a, double b) {
    if (k <= a) return 0.0;
    if (k >= b) return 1.0;
    const double x = (k - a) / (b - a);
    return x * x * (3.0 - 2.0 * x);
}

// ---- stream recorder ----
struct Recorder {
    miyura::Sha256 total;
    std::vector<uint8_t> frame;
    std::vector<std::string> frame_hex;
    uint64_t bytes = 0u;
    uint64_t hits[8] = {0, 0, 0, 0, 0, 0, 0, 0};  // aggregate hit counts over the run (coverage note in the manifest)
    uint32_t sat_or = 0u;                         // union of aggregate saturation masks

    template <class T>
    void put(const T* p, size_t n) {
        const uint8_t* b = reinterpret_cast<const uint8_t*>(p);
        frame.insert(frame.end(), b, b + sizeof(T) * n);
    }
    void put_u32(uint32_t v) { put(&v, 1); }
    void end_frame() {
        uint8_t d[32];
        miyura::sha256(frame.data(), frame.size(), d);
        char hx[17];
        for (int i = 0; i < 8; ++i) std::snprintf(hx + 2 * i, 3, "%02x", d[i]);
        frame_hex.emplace_back(hx);
        total.update(frame.data(), frame.size());
        bytes += frame.size();
        frame.clear();
    }
    std::string total_hex() {
        uint8_t d[32];
        total.finish(d);
        std::string s;
        char b[3];
        for (int i = 0; i < 32; ++i) {
            std::snprintf(b, sizeof b, "%02x", d[i]);
            s += b;
        }
        return s;
    }
};

// How the instances under test are created (the same 20 scenarios must match the manifest through every path).
// single-variable edits of a scenario's descriptor or frame inputs, applied on copies, so the
// scenario code itself stays as recorded.
struct DescEdit {
    MiyuraModelDesc desc{};
    std::vector<MiyuraChainDesc> chains;
    std::vector<std::vector<MiyuraChainNodeDesc>> nodes;
    std::vector<MiyuraColliderDesc> colliders;
    std::vector<MiyuraSheetDesc> sheets;

    explicit DescEdit(const MiyuraModelDesc& d) : desc(d) {
        chains.assign(d.chains, d.chains + d.chain_count);
        for (const auto& c : chains) nodes.emplace_back(c.nodes, c.nodes + c.node_count);
        colliders.assign(d.colliders, d.colliders + d.collider_count);
        sheets.assign(d.sheets, d.sheets + d.sheet_count);
    }
    const MiyuraModelDesc& finish() {
        for (size_t i = 0; i < chains.size(); ++i) chains[i].nodes = nodes[i].data();
        desc.chains = chains.empty() ? nullptr : chains.data();
        desc.colliders = colliders.empty() ? nullptr : colliders.data();
        desc.sheets = sheets.empty() ? nullptr : sheets.data();
        return desc;
    }
};

struct FrameEdit {
    uint32_t k = 0u;  // the scenario's frame number (frame_index as the scenario wrote it)
    MiyuraFrameInput in{};
    std::vector<MiyuraPinTarget> pins;
    std::vector<float> chain_pinw;  // empty: no override
    bool drop_chain_pinw = false;
};

struct CreateMode {
    int desc_minor = -1;  // -1: as built (MIYURA_ABI_MINOR); 0: a 2.0 caller's descriptor
    bool via_create_ex = false;  // miyura_create_ex(profile 3, REFERENCE, no extensions) instead of miyura_create
    std::function<void(DescEdit&)> edit_desc;
    std::function<void(FrameEdit&)> edit_frame;
    bool payload_only = false;  // record snapshots without header and trailer (they carry the model digest)
    // select these test fixtures (version 1) through create_ex, and record of each snapshot only the base
    // persistent state (v2 or v3), so a run with fixtures compares with a run without.
    std::vector<uint32_t> ext_ids;
    bool base_only = false;
};
CreateMode g_mode;
uint32_t g_chain_nodes = 0u;  // total chain nodes of the instance last created under test

MiyuraStatus create_under_test(const MiyuraModelDesc& d0, MiyuraInstance** out) {
    DescEdit de(d0);
    if (g_mode.edit_desc) g_mode.edit_desc(de);
    const MiyuraModelDesc& d = g_mode.edit_desc ? de.finish() : d0;
    g_chain_nodes = 0u;
    for (uint32_t c = 0; c < d.chain_count; ++c) g_chain_nodes += d.chains[c].node_count;
    MiyuraModelDesc dd = d;
    if (g_mode.desc_minor >= 0) dd.abi_minor = static_cast<uint32_t>(g_mode.desc_minor);
    if (g_mode.via_create_ex || !g_mode.ext_ids.empty()) {
        std::vector<MiyuraExtensionSelect> sel;
        for (uint32_t id : g_mode.ext_ids) sel.push_back({id, 1u});
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = MIYURA_PROFILE_VERSION_3;
        ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
        ci.model = &dd;
        ci.extension_count = static_cast<uint32_t>(sel.size());
        ci.extensions = sel.empty() ? nullptr : sel.data();
        return miyura_create_ex(&ci, out, nullptr);
    }
    return miyura_create(&dd, out);
}

// The scenario's lifecycle calls, with g_mode.edit_frame applied to a copy of the frame input.
template <typename F>
MiyuraStatus with_frame(const MiyuraFrameInput* in, F call) {
    if (!g_mode.edit_frame) return call(in);
    FrameEdit fe;
    fe.k = static_cast<uint32_t>(in->frame_index);
    fe.in = *in;
    if (in->pin_target_count) fe.pins.assign(in->pin_targets, in->pin_targets + in->pin_target_count);
    if (in->chain_pin_weights_override) fe.chain_pinw.assign(in->chain_pin_weights_override, in->chain_pin_weights_override + g_chain_nodes);
    g_mode.edit_frame(fe);
    fe.in.pin_target_count = static_cast<uint32_t>(fe.pins.size());
    fe.in.pin_targets = fe.pins.empty() ? nullptr : fe.pins.data();
    fe.in.chain_pin_weights_override = (fe.chain_pinw.empty() || fe.drop_chain_pinw) ? nullptr : fe.chain_pinw.data();
    return call(&fe.in);
}
MiyuraStatus step_ut(MiyuraInstance* inst, const MiyuraFrameInput* in, MiyuraFrameOutput* out) {
    return with_frame(in, [&](const MiyuraFrameInput* f) { return miyura_step(inst, f, out); });
}
MiyuraStatus reset_ut(MiyuraInstance* inst, const MiyuraFrameInput* in, uint32_t n) {
    return with_frame(in, [&](const MiyuraFrameInput* f) { return miyura_reset(inst, f, n); });
}
MiyuraStatus warmup_ut(MiyuraInstance* inst, const MiyuraFrameInput* in, uint32_t n) {
    return with_frame(in, [&](const MiyuraFrameInput* f) { return miyura_warmup(inst, f, n); });
}

// One instance under test plus its output buffers.
struct Rig {
    MiyuraInstance* inst = nullptr;
    uint32_t chain_nodes = 0u, sheet_bones = 0u, chains = 0u, sheets = 0u;
    std::vector<float> cm, sb;
    MiyuraFrameOutput out{};

    Rig(const MiyuraModelDesc& d, uint32_t nodes) {
        chain_nodes = nodes;
        chains = d.chain_count;
        sheets = d.sheet_count;
        for (uint32_t s = 0; s < d.sheet_count; ++s) sheet_bones += d.sheets[s].col_count * d.sheets[s].row_count;
        CHECK_EQ(create_under_test(d, &inst), MIYURA_OK);
        cm.assign(static_cast<size_t>(chain_nodes) * 16u, 0.0f);
        sb.assign(static_cast<size_t>(sheet_bones) * 16u, 0.0f);
        out.struct_size = sizeof out;
        out.chain_node_capacity = chain_nodes;
        out.out_chain_transforms_4x4 = chain_nodes ? cm.data() : nullptr;
        out.sheet_bone_capacity = sheet_bones;
        out.out_sheet_bone_transforms_4x4 = sheet_bones ? sb.data() : nullptr;
    }
    ~Rig() {
        if (inst) miyura_destroy(inst);
    }
    Rig(const Rig&) = delete;
    Rig& operator=(const Rig&) = delete;
};

void record_frame(Recorder& rec, Rig& rig, MiyuraStatus st, uint32_t k, bool snapshot) {
    rec.put_u32(k);
    rec.put_u32(static_cast<uint32_t>(st));
    rec.put(rig.cm.data(), rig.cm.size());
    rec.put(rig.sb.data(), rig.sb.size());
    for (uint32_t s = 0; s < rig.sheets; ++s) {
        uint32_t pc = 0u, ec = 0u;
        CHECK_EQ(miyura_read_sheet_debug_mesh(rig.inst, s, nullptr, 0u, &pc, nullptr, 0u, &ec), MIYURA_OK);
        std::vector<MiyuraSheetDebugParticle> pts(pc);
        for (auto& p : pts) p.struct_size = sizeof p;
        uint32_t got = 0u;
        CHECK_EQ(miyura_read_sheet_debug_mesh(rig.inst, s, pts.data(), pc, &got, nullptr, 0u, nullptr), MIYURA_OK);
        rec.put_u32(got);
        for (const auto& p : pts) {
            rec.put_u32(p.flags);
            rec.put(&p.grid_col, 1);
            rec.put(&p.grid_row, 1);
            rec.put(p.pos, 3);
            rec.put(&p.inv_mass, 1);
        }
    }
    auto put_stats = [&](uint32_t kind, int32_t idx) {
        MiyuraFrameStats fs{};
        fs.struct_size = sizeof fs;
        CHECK_EQ(miyura_read_stats(rig.inst, kind, idx, &fs), MIYURA_OK);
        rec.put(&fs, 1);
        if (kind == MIYURA_BODY_KIND_ALL) {
            for (int h = 0; h < 8; ++h) rec.hits[h] += fs.hit_counts[h];
            rec.sat_or |= fs.saturation_mask;
        }
    };
    put_stats(MIYURA_BODY_KIND_ALL, -1);
    for (uint32_t c = 0; c < rig.chains; ++c) put_stats(MIYURA_BODY_KIND_CHAIN, static_cast<int32_t>(c));
    for (uint32_t s = 0; s < rig.sheets; ++s) put_stats(MIYURA_BODY_KIND_SHEET, static_cast<int32_t>(s));
    if (snapshot) {
        size_t n = 0u;
        CHECK_EQ(miyura_snapshot_size(rig.inst, &n), MIYURA_OK);
        std::vector<uint8_t> snap(n);
        size_t w = 0u;
        CHECK_EQ(miyura_snapshot_save(rig.inst, snap.data(), n, &w), MIYURA_OK);
        if (g_mode.base_only) {  // base persistent state only (v2: after the 64-byte header; v3: after 192 bytes)
            uint32_t ver = 0u;
            std::memcpy(&ver, snap.data() + 8u, 4u);
            uint64_t base = w - 96u;
            size_t at = 64u;
            if (ver == 3u) {
                std::memcpy(&base, snap.data() + 48u, 8u);
                at = 192u;
            }
            rec.put_u32(static_cast<uint32_t>(base));
            rec.put(snap.data() + at, static_cast<size_t>(base));
        } else if (g_mode.payload_only) {  // persistent state only: header (model digest) and trailer left out
            rec.put_u32(static_cast<uint32_t>(w - 96u));
            rec.put(snap.data() + 64u, w - 96u);
        } else {
            rec.put_u32(static_cast<uint32_t>(w));
            rec.put(snap.data(), w);
        }
    }
    rec.end_frame();
}

// ---- scenario building blocks ----
MiyuraSheetDesc ring_sheet(std::vector<float>& rest, std::vector<uint32_t>& nf, uint32_t C, uint32_t R, float rad,
                           float flare, float dy, uint32_t topology) {
    rest.assign(static_cast<size_t>(C) * R * 3u, 0.0f);
    nf.assign(static_cast<size_t>(C) * R, 0u);
    for (uint32_t r = 0; r < R; ++r) {
        const float rr = rad + flare * static_cast<float>(r);
        for (uint32_t c = 0; c < C; ++c) {
            float x, z;
            if (topology == MIYURA_SHEET_TOPO_CLOSED_RING) {
                ring_point(c, C, rr, &x, &z);
            } else {  // open front panel: a flat strip in x, slightly curved forward
                x = (static_cast<float>(c) - 0.5f * static_cast<float>(C - 1u)) * 0.04f;
                z = rr - 0.02f * x * x * 25.0f;
            }
            const size_t i = static_cast<size_t>(r) * C + c;
            rest[i * 3u + 0u] = x;
            rest[i * 3u + 1u] = -dy * static_cast<float>(r);
            rest[i * 3u + 2u] = z;
            if (r == 0u) nf[i] = MIYURA_SHEET_NODE_FLAG_PINNED;
        }
    }
    MiyuraSheetDesc sd{};
    sd.struct_size = sizeof sd;
    sd.topology_kind = topology;
    sd.binding_mode = MIYURA_SHEET_BIND_BONE_LATTICE;
    sd.subdiv_level = 1u;
    sd.flags = MIYURA_SHEET_FLAG_GRAVITY;
    sd.col_count = C;
    sd.row_count = R;
    sd.xpbd_iterations = 4u;
    sd.root_transform_slot = 0;
    sd.ref_frame_slot = -1;
    sd.collision_layer_mask = 0xFFFFFFFFu;
    sd.area_density = 0.20f;
    sd.warp_compliance = 5.0e-6f;
    sd.weft_compliance = 1.5e-5f;
    sd.shear_compliance = 3.0e-4f;
    sd.bend_compliance = 1.0e-2f;
    sd.edge_bend_boost = 1.0f;
    sd.damping_rate = 2.5f;
    sd.gravity_scale = 1.0f;
    sd.root_linear_inertia_scale = 1.0f;
    sd.root_angular_inertia_scale = 1.0f;
    sd.thickness = 0.004f;
    sd.surface_friction = 0.1f;
    sd.max_speed_mps = 12.0f;
    sd.rest_positions_xyz = rest.data();
    sd.node_flags = nf.data();
    return sd;
}

// Hips root (slot 0): walk forward, turn, sudden stop, small hop.
Mat4 hips_pose(uint32_t k, float y0) {
    const double kk = static_cast<double>(k);
    const float z = static_cast<float>(0.6 * ramp(kk, 5.0, 45.0));
    const float y = y0 + static_cast<float>(0.05 * (ramp(kk, 60.0, 66.0) - ramp(kk, 66.0, 72.0)));
    const double turn = 0.45 * (ramp(kk, 20.0, 50.0) - 0.6 * ramp(kk, 50.0, 56.0));
    return rot_y_t(turn, 0.0f, y, z);
}

// Leg capsule slot transforms following the hips, the left leg swinging forward and up.
Mat4 leg_pose(uint32_t k, bool left, float hip_y) {
    const double kk = static_cast<double>(k);
    const float z = static_cast<float>(0.6 * ramp(kk, 5.0, 45.0));
    const double swing = (left ? 0.5 : -0.3) * (ramp(kk, 10.0, 25.0) - ramp(kk, 25.0, 40.0));
    Mat4 m = mat_identity();
    float c, s;
    cayley(swing, &c, &s);  // rotation about X
    m.m[5] = c;
    m.m[6] = -s;
    m.m[9] = s;
    m.m[10] = c;
    m.m[3] = left ? -0.09f : 0.09f;
    m.m[7] = hip_y;
    m.m[11] = z;
    return m;
}

struct Scenario {
    const char* name;
    std::function<void(Recorder&)> run;
};

constexpr uint32_t kFrames = 90u;

bool snap_frame(uint32_t k) { return (k % 30u) == 0u || k == kFrames; }

// Generic chain scenario: one model, the hips pose on slot 0, optional extra per-frame tweaks.
void run_chain_model(Recorder& rec, ModelBuilder& mb, uint32_t coll_slots,
                     const std::function<void(uint32_t, FrameBuilder&)>& tweak = nullptr, uint32_t warmup = 0u) {
    mb.finalize();
    Rig rig(mb.desc, mb.total_chain_nodes());
    if (!rig.inst) return;
    auto pose = [&](uint32_t k, FrameBuilder& fb) {
        for (size_t r = 0; r < fb.roots.size(); ++r) {
            fb.roots[r] = hips_pose(k, 1.0f);
            fb.roots[r].m[3] += 0.06f * static_cast<float>(r);
        }
        for (uint32_t c = 0; c < coll_slots; ++c) fb.coll_mats[c] = leg_pose(k, (c & 1u) == 0u, 0.95f);
        fb.in.frame_index = k;
        if (tweak) tweak(k, fb);
        fb.finalize();
    };
    FrameBuilder f0(mb.desc.root_transform_slot_count, coll_slots);
    pose(0u, f0);
    CHECK_EQ(reset_ut(rig.inst, &f0.in, warmup), MIYURA_OK);
    for (uint32_t k = 1u; k <= kFrames; ++k) {
        FrameBuilder fb(mb.desc.root_transform_slot_count, coll_slots);
        pose(k, fb);
        const MiyuraStatus st = step_ut(rig.inst, &fb.in, &rig.out);
        CHECK_EQ(st, MIYURA_OK);
        record_frame(rec, rig, st, k, snap_frame(k));
    }
}

void add_spring_chain(ModelBuilder& mb, uint32_t profile, uint32_t flags, int32_t slot, uint32_t n = 8u) {
    const uint32_t ch = mb.add_hanging_chain(n, 0.05f, slot);
    MiyuraChainDesc& c = mb.chains[ch];
    c.solver_profile = profile;
    c.flags = flags;
    c.damping_rate = 2.0f * 0.9f * c.stiffness_rate;  // zeta 0.9 against omega = stiffness_rate
    for (uint32_t i = 1u; i < n; ++i) {
        MiyuraChainNodeDesc& nd = mb.nodes[ch][i];
        nd.stiffness_mul = 1.0f + 1.5f * static_cast<float>(n - 1u - i) / static_cast<float>(n - 1u);
        nd.damping_mul = nd.stiffness_mul;
        nd.flags |= MIYURA_NODE_FLAG_HAS_LOCAL_CONE;
        nd.cone_limit_pos_x = 0.30f;
        nd.cone_limit_neg_x = 0.25f;
        nd.cone_limit_pos_z = 0.35f;
        nd.cone_limit_neg_z = 0.20f;
    }
    c.angle_limit_softness = 0.6f;
}

std::vector<Scenario> scenarios() {
    std::vector<Scenario> v;

    v.push_back({"spring_chain_limits", [](Recorder& rec) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING,
                         MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ANGLE_LIMIT | MIYURA_CHAIN_FLAG_SPEED_CAP, 0);
        mb.nodes[0][4].flags |= MIYURA_NODE_FLAG_LIMIT_ANGULAR_SPEED;
        mb.nodes[0][4].max_angular_speed = 18.0f;
        run_chain_model(rec, mb, 0u);
    }});

    v.push_back({"aero_strip_wind", [](Recorder& rec) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_AERO_STRIP,
                         MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND | MIYURA_CHAIN_FLAG_AERO_DRAG |
                             MIYURA_CHAIN_FLAG_WETNESS, 0, 10u);
        mb.chains[0].aero_drag = 0.8f;
        mb.chains[0].aero_lift = 0.3f;
        mb.chains[0].wind_response = 1.5f;
        mb.chains[0].wetness = 0.25f;
        run_chain_model(rec, mb, 0u, [](uint32_t k, FrameBuilder& fb) {
            fb.has_wind = true;
            fb.wind.flags = MIYURA_WIND_FLAG_ENABLED | MIYURA_WIND_FLAG_GUST | MIYURA_WIND_FLAG_SPATIAL_PHASE;
            fb.wind.base_velocity_mps[0] = 3.0f;
            fb.wind.base_velocity_mps[2] = -1.0f;
            fb.wind.gust_amplitude_mps = 1.5f;
            fb.wind.gust_freq_hz = 0.7f;
            fb.wind.spatial_wave_number = 2.0f;
            fb.wind.turbulence_amplitude_mps = 0.5f;
            fb.wind.turbulence_freq_hz = 2.0f;
            fb.wind.seed = 12345u;
            fb.in.sim_time_seconds = static_cast<double>(k) / 60.0;
        });
    }});

    v.push_back({"inertial_pendulum", [](Recorder& rec) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM,
                         MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ANGLE_LIMIT, 0, 6u);
        mb.chains[0].root_linear_inertia_scale = 0.7f;
        mb.chains[0].root_angular_inertia_scale = 0.5f;
        run_chain_model(rec, mb, 0u);
    }});

    v.push_back({"relative_damping", [](Recorder& rec) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING,
                         MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ANGLE_LIMIT | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING |
                             MIYURA_CHAIN_FLAG_AERO_DRAG, 0, 12u);
        mb.chains[0].aero_drag = 0.4f;
        run_chain_model(rec, mb, 0u);
    }});

    v.push_back({"colliders_ccd_kinds", [](Recorder& rec) {
        ModelBuilder mb;
        mb.desc.root_transform_slot_count = 3u;
        for (int32_t s = 0; s < 3; ++s)
            add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING, MIYURA_CHAIN_FLAG_GRAVITY, s, 8u);
        mb.desc.collider_transform_slot_count = 2u;
        mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.colliders.push_back(default_capsule_collider(1, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        MiyuraColliderDesc tc = default_capsule_collider(-1, 0xFFFFFFFFu, 0.0f, 0.75f, 0.12f, 0.12f, 0.70f, 0.12f, 0.05f);
        tc.kind = MIYURA_COLLIDER_TAPERED_CAPSULE;
        tc.flags = 0u;
        tc.radii[1] = 0.02f;
        mb.colliders.push_back(tc);
        MiyuraColliderDesc el = default_sphere_collider(-1, 0xFFFFFFFFu, 0.06f, 0.80f, -0.08f, 0.07f);
        el.kind = MIYURA_COLLIDER_ELLIPSOID;
        el.radii[1] = 0.04f;
        el.radii[2] = 0.09f;
        mb.colliders.push_back(el);
        MiyuraColliderDesc ob = default_sphere_collider(-1, 0xFFFFFFFFu, 0.12f, 0.78f, 0.0f, 0.05f);
        ob.kind = MIYURA_COLLIDER_OBB;
        ob.radii[1] = 0.03f;
        ob.radii[2] = 0.06f;
        mb.colliders.push_back(ob);
        MiyuraColliderDesc pl = default_sphere_collider(-1, 0xFFFFFFFFu, 0.0f, 0.62f, 0.0f, 0.0f);
        pl.kind = MIYURA_COLLIDER_HALF_SPACE_PLANE;
        pl.p1[1] = 1.0f;
        mb.colliders.push_back(pl);
        mb.colliders[0].barrier_width = 0.01f;
        mb.colliders[0].barrier_stiffness = 0.5f;
        mb.colliders[0].flags |= MIYURA_COLL_FLAG_NEAR_BARRIER;
        run_chain_model(rec, mb, 2u);
    }});

    v.push_back({"ground_chain", [](Recorder& rec) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING,
                         MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_GROUND | MIYURA_CHAIN_FLAG_ANGLE_LIMIT, 0, 16u);
        mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION;
        mb.ground.offset = 0.45f;
        mb.ground.margin = 0.005f;
        mb.ground.restitution = 0.1f;
        mb.ground.stiffness_scale = 1.0f;
        run_chain_model(rec, mb, 0u, [](uint32_t k, FrameBuilder& fb) {
            if (k >= 70u && k < 80u) {  // ground override: a step that rises under the chain
                fb.has_ground_ovr = true;
                fb.ground_ovr = default_ground_disabled();
                fb.ground_ovr.flags = MIYURA_GROUND_FLAG_ENABLED;
                fb.ground_ovr.offset = 0.55f;
                fb.ground_ovr.stiffness_scale = 1.0f;
            }
        });
    }});

    v.push_back({"root_exit_side_history", [](Recorder& rec) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING,
                         MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ROOT_EXIT | MIYURA_CHAIN_FLAG_SIDE_HISTORY, 0);
        mb.chains[0].root_exit_margin = 0.01f;
        mb.chains[0].side_history_normal[2] = 1.0f;
        mb.chains[0].side_history_threshold = 0.02f;
        mb.desc.collider_transform_slot_count = 1u;
        // static capsule around the chain's rest root (the root starts inside it and walks out forward)
        mb.colliders.push_back(default_capsule_collider(-1, 0xFFFFFFFFu, 0.0f, 1.02f, 0.02f, 0.0f, 0.60f, 0.02f, 0.04f));
        mb.colliders[0].flags = 0u;
        MiyuraColliderOverride ov{};
        ov.struct_size = sizeof ov;
        ov.collider_index = 0u;
        ov.flags = MIYURA_COLL_OVR_MIN_NODE_GATE | MIYURA_COLL_OVR_TIGHTEN_RADIUS;
        ov.radius_scale = 0.8f;
        ov.min_node_index = 2u;
        mb.overrides[0].push_back(ov);
        run_chain_model(rec, mb, 1u);
    }});

    v.push_back({"sheet_closed_ring", [](Recorder& rec) {
        std::vector<float> rest;
        std::vector<uint32_t> nf;
        MiyuraSheetDesc sd = ring_sheet(rest, nf, 16u, 6u, 0.13f, 0.02f, 0.06f, MIYURA_SHEET_TOPO_CLOSED_RING);
        sd.flags |= MIYURA_SHEET_FLAG_REST_SHAPE | MIYURA_SHEET_FLAG_GROUND | MIYURA_SHEET_FLAG_SWEPT_CCD |
                    MIYURA_SHEET_FLAG_EDGE_ANTI_CURL;
        ModelBuilder mb;
        mb.desc.collider_transform_slot_count = 2u;
        mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.colliders.push_back(default_capsule_collider(1, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED;
        mb.ground.offset = 0.5f;
        mb.ground.stiffness_scale = 1.0f;
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        Rig rig(mb.desc, 0u);
        if (!rig.inst) return;
        auto pose = [&](uint32_t k, FrameBuilder& fb) {
            fb.roots[0] = hips_pose(k, 1.0f);
            fb.coll_mats[0] = leg_pose(k, true, 0.95f);
            fb.coll_mats[1] = leg_pose(k, false, 0.95f);
            fb.in.frame_index = k;
            fb.finalize();
        };
        FrameBuilder f0(1u, 2u);
        pose(0u, f0);
        CHECK_EQ(reset_ut(rig.inst, &f0.in, 0u), MIYURA_OK);
        for (uint32_t k = 1u; k <= kFrames; ++k) {
            FrameBuilder fb(1u, 2u);
            pose(k, fb);
            const MiyuraStatus st = step_ut(rig.inst, &fb.in, &rig.out);
            CHECK_EQ(st, MIYURA_OK);
            record_frame(rec, rig, st, k, snap_frame(k));
        }
    }});

    v.push_back({"sheet_open_aero", [](Recorder& rec) {
        std::vector<float> rest;
        std::vector<uint32_t> nf;
        MiyuraSheetDesc sd = ring_sheet(rest, nf, 7u, 6u, 0.12f, 0.0f, 0.07f, MIYURA_SHEET_TOPO_OPEN_GRID);
        sd.flags |= MIYURA_SHEET_FLAG_WIND | MIYURA_SHEET_FLAG_AERO | MIYURA_SHEET_FLAG_EDGE_ANTI_CURL;
        sd.aero_drag = 0.6f;
        sd.aero_lift = 0.2f;
        sd.wind_response = 1.0f;
        sd.edge_bend_boost = 2.0f;
        ModelBuilder mb;
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        Rig rig(mb.desc, 0u);
        if (!rig.inst) return;
        auto pose = [&](uint32_t k, FrameBuilder& fb) {
            fb.roots[0] = hips_pose(k, 1.2f);
            fb.has_wind = true;
            fb.wind.flags = MIYURA_WIND_FLAG_ENABLED | MIYURA_WIND_FLAG_GUST;
            fb.wind.base_velocity_mps[2] = 2.0f;
            fb.wind.gust_amplitude_mps = 1.0f;
            fb.wind.gust_freq_hz = 1.1f;
            fb.in.sim_time_seconds = static_cast<double>(k) / 60.0;
            fb.in.frame_index = k;
            fb.finalize();
        };
        FrameBuilder f0(1u, 0u);
        pose(0u, f0);
        CHECK_EQ(reset_ut(rig.inst, &f0.in, 0u), MIYURA_OK);
        for (uint32_t k = 1u; k <= kFrames; ++k) {
            FrameBuilder fb(1u, 0u);
            pose(k, fb);
            const MiyuraStatus st = step_ut(rig.inst, &fb.in, &rig.out);
            CHECK_EQ(st, MIYURA_OK);
            record_frame(rec, rig, st, k, snap_frame(k));
        }
    }});

    // Chain outside a closed ring with the sheet guard on (dual solver), plus per-column attach on a second ring.
    auto dual = [](Recorder& rec, bool attach, bool rotation) {
        std::vector<float> rest;
        std::vector<uint32_t> nf;
        MiyuraSheetDesc sd = ring_sheet(rest, nf, 12u, 5u, 0.15f, 0.015f, 0.07f, MIYURA_SHEET_TOPO_CLOSED_RING);
        sd.flags |= MIYURA_SHEET_FLAG_REST_SHAPE;
        std::vector<MiyuraSheetColumnAttach> ca(12u);
        if (attach) {
            for (uint32_t c = 0; c < 12u; ++c) {
                const bool right = rest[c * 3u] > 0.0f;
                MiyuraSheetColumnAttach& a = ca[c];
                a = MiyuraSheetColumnAttach{};
                a.struct_size = sizeof a;
                a.transform_slot = right ? 1 : 2;
                a.flags = rotation ? MIYURA_SHEET_ATTACH_FLAG_ROTATION : 0u;
                for (int e = 0; e < 16; ++e) a.root_in_slot_rest[e] = (e % 5 == 0) ? 1.0f : 0.0f;
                a.root_in_slot_rest[3] = right ? -0.09f : 0.09f;
                a.root_in_slot_rest[7] = 0.05f;
            }
            sd.column_attach = ca.data();
        }
        ModelBuilder mb;
        mb.desc.root_transform_slot_count = 4u;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING,
                         MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_SHEET_GUARD | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING,
                         3, 7u);
        mb.chains[0].sheet_guard_mask = 1u;
        for (auto& nd : mb.nodes[0]) nd.radius = 0.012f;
        mb.desc.collider_transform_slot_count = 2u;
        mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.colliders.push_back(default_capsule_collider(1, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        Rig rig(mb.desc, mb.total_chain_nodes());
        if (!rig.inst) return;
        auto pose = [&](uint32_t k, FrameBuilder& fb) {
            fb.roots[0] = hips_pose(k, 1.0f);
            const Mat4 l = leg_pose(k, true, 0.95f), r = leg_pose(k, false, 0.95f);
            fb.roots[1] = r;  // right leg slot
            fb.roots[2] = l;  // left leg slot
            fb.roots[3] = hips_pose(k, 1.0f);
            fb.roots[3].m[3] += 0.19f;
            fb.coll_mats[0] = l;
            fb.coll_mats[1] = r;
            fb.in.frame_index = k;
            fb.in.flags = (k % 10u == 0u) ? MIYURA_FRAME_FLAG_DIAG_RESIDUALS : 0u;
            fb.finalize();
        };
        FrameBuilder f0(4u, 2u);
        pose(0u, f0);
        CHECK_EQ(reset_ut(rig.inst, &f0.in, 0u), MIYURA_OK);
        for (uint32_t k = 1u; k <= kFrames; ++k) {
            FrameBuilder fb(4u, 2u);
            pose(k, fb);
            const MiyuraStatus st = step_ut(rig.inst, &fb.in, &rig.out);
            CHECK_EQ(st, MIYURA_OK);
            record_frame(rec, rig, st, k, snap_frame(k));
        }
    };
    v.push_back({"dual_solver_guard", [dual](Recorder& rec) { dual(rec, false, false); }});
    v.push_back({"column_attach_translate", [dual](Recorder& rec) { dual(rec, true, false); }});
    v.push_back({"column_attach_rotation", [dual](Recorder& rec) { dual(rec, true, true); }});

    // Lifecycle: warmup on reset, pause, skip, explicit warmup, reset-to-pose, reset-state, inertia override, pins.
    v.push_back({"lifecycle_controls", [](Recorder& rec) {
        ModelBuilder mb;
        mb.desc.root_transform_slot_count = 2u;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING, MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ANGLE_LIMIT, 0);
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM, MIYURA_CHAIN_FLAG_GRAVITY, 1, 6u);
        mb.nodes[0][7].flags |= MIYURA_NODE_FLAG_ALLOW_PIN_BLEND;
        mb.chains[0].pin_blend_weight = 0.5f;
        mb.desc.warmup_steps_default = 4u;
        mb.finalize();
        Rig rig(mb.desc, mb.total_chain_nodes());
        if (!rig.inst) return;
        std::vector<float> pinw(mb.total_chain_nodes(), 0.0f);
        auto pose = [&](uint32_t k, FrameBuilder& fb) {
            fb.roots[0] = hips_pose(k, 1.0f);
            fb.roots[1] = hips_pose(k, 1.0f);
            fb.roots[1].m[3] += 0.1f;
            if (k >= 50u && k < 55u) fb.roots[0].m[3] += 1.5f;  // teleport-sized jump, then back
            fb.in.frame_index = k;
            uint32_t fl = 0u;
            if (k >= 12u && k < 16u) fl |= MIYURA_FRAME_FLAG_PAUSE;
            if (k == 20u || k == 21u) fl |= MIYURA_FRAME_FLAG_SKIP_SOLVE;
            if (k == 40u) fl |= MIYURA_FRAME_FLAG_RESET_TO_POSE;
            if (k == 50u) fl |= MIYURA_FRAME_FLAG_RESET_STATE;
            if (k >= 60u && k < 70u) {
                fl |= MIYURA_FRAME_FLAG_OVERRIDE_LINEAR_INERTIA;
                fb.in.override_linear_inertia_scale = 0.25f;
            }
            if (k == 50u) fb.in.warmup_steps_override = 3u;
            if (k >= 75u && k < 85u) {
                MiyuraPinTarget pt{};
                pt.struct_size = sizeof pt;
                pt.body_kind = MIYURA_BODY_KIND_CHAIN;
                pt.body_index = 0u;
                pt.node_index = 7u;
                pt.target_pos[0] = fb.roots[0].m[3] + 0.15f;
                pt.target_pos[1] = 0.75f;
                pt.target_pos[2] = fb.roots[0].m[11] + 0.1f;
                pt.weight = 0.6f;
                fb.pins.push_back(pt);
                pinw[7] = 0.6f;
                fb.in.chain_pin_weights_override = pinw.data();
            }
            fl |= (k % 15u == 0u) ? MIYURA_FRAME_FLAG_DIAG_RESIDUALS : 0u;
            fb.in.flags = fl;
            fb.finalize();
        };
        FrameBuilder f0(2u, 0u);
        pose(0u, f0);
        CHECK_EQ(reset_ut(rig.inst, &f0.in, 6u), MIYURA_OK);
        for (uint32_t k = 1u; k <= kFrames; ++k) {
            FrameBuilder fb(2u, 0u);
            pose(k, fb);
            if (k == 30u) CHECK_EQ(warmup_ut(rig.inst, &fb.in, 5u), MIYURA_OK);
            const MiyuraStatus st = step_ut(rig.inst, &fb.in, &rig.out);
            CHECK_EQ(st, MIYURA_OK);
            record_frame(rec, rig, st, k, snap_frame(k));
        }
    }});

    // Time adapter: three policies against an uneven host frame clock (drops, a long stall, time scale).
    auto timed = [](Recorder& rec, uint32_t policy, float time_scale) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING, MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ANGLE_LIMIT, 0);
        mb.time_cfg.policy = policy;
        mb.time_cfg.max_substeps = 4u;
        mb.time_cfg.fixed_dt_seconds = 1.0f / 120.0f;
        mb.time_cfg.time_scale = time_scale;
        mb.finalize();
        Rig rig(mb.desc, mb.total_chain_nodes());
        if (!rig.inst) return;
        double t = 0.0;
        auto pose = [&](uint32_t k, FrameBuilder& fb) {
            float dt = 1.0f / 60.0f;
            if (k % 7u == 3u) dt = 1.0f / 30.0f;
            if (k % 11u == 5u) dt = 1.0f / 144.0f;
            if (k == 45u) dt = 0.2f;  // stall beyond max_dt_clamp
            if (k == 46u) dt = 0.0f;  // zero-length frame
            t += static_cast<double>(dt);
            fb.in.dt_seconds = dt;
            fb.in.sim_time_seconds = t;
            fb.roots[0] = hips_pose(k, 1.0f);
            fb.in.frame_index = k;
            fb.finalize();
        };
        FrameBuilder f0(1u, 0u);
        pose(0u, f0);
        CHECK_EQ(reset_ut(rig.inst, &f0.in, 0u), MIYURA_OK);
        for (uint32_t k = 1u; k <= kFrames; ++k) {
            FrameBuilder fb(1u, 0u);
            pose(k, fb);
            const MiyuraStatus st = step_ut(rig.inst, &fb.in, &rig.out);
            CHECK_EQ(st, MIYURA_OK);
            record_frame(rec, rig, st, k, snap_frame(k));
        }
    };
    v.push_back({"time_fixed60", [timed](Recorder& rec) { timed(rec, MIYURA_TIME_POLICY_FIXED_60, 1.0f); }});
    v.push_back({"time_substep_fixed", [timed](Recorder& rec) { timed(rec, MIYURA_TIME_POLICY_SUBSTEP_FIXED, 1.0f); }});
    v.push_back({"time_variable_clamped", [timed](Recorder& rec) { timed(rec, MIYURA_TIME_POLICY_VARIABLE_DT_CLAMPED, 1.0f); }});
    v.push_back({"time_substep_scaled", [timed](Recorder& rec) { timed(rec, MIYURA_TIME_POLICY_SUBSTEP_FIXED, 0.5f); }});

    // Snapshot resume: run 45 frames, save, load into a fresh instance, continue; must equal the uninterrupted run.
    v.push_back({"snapshot_resume", [](Recorder& rec) {
        std::vector<float> rest;
        std::vector<uint32_t> nf;
        MiyuraSheetDesc sd = ring_sheet(rest, nf, 12u, 5u, 0.15f, 0.015f, 0.07f, MIYURA_SHEET_TOPO_CLOSED_RING);
        sd.flags |= MIYURA_SHEET_FLAG_REST_SHAPE;
        ModelBuilder mb;
        mb.desc.root_transform_slot_count = 2u;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING,
                         MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ANGLE_LIMIT | MIYURA_CHAIN_FLAG_RELATIVE_DAMPING, 1);
        mb.desc.collider_transform_slot_count = 2u;
        mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.colliders.push_back(default_capsule_collider(1, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        auto pose = [&](uint32_t k, FrameBuilder& fb) {
            fb.roots[0] = hips_pose(k, 1.0f);
            fb.roots[1] = hips_pose(k, 1.0f);
            fb.roots[1].m[3] += 0.2f;
            fb.coll_mats[0] = leg_pose(k, true, 0.95f);
            fb.coll_mats[1] = leg_pose(k, false, 0.95f);
            fb.in.frame_index = k;
            fb.finalize();
        };
        Rig a(mb.desc, mb.total_chain_nodes());
        Rig b(mb.desc, mb.total_chain_nodes());
        if (!a.inst || !b.inst) return;
        FrameBuilder f0(2u, 2u);
        pose(0u, f0);
        CHECK_EQ(reset_ut(a.inst, &f0.in, 0u), MIYURA_OK);
        CHECK_EQ(reset_ut(b.inst, &f0.in, 0u), MIYURA_OK);
        for (uint32_t k = 1u; k <= kFrames; ++k) {
            FrameBuilder fb(2u, 2u);
            pose(k, fb);
            const MiyuraStatus st = step_ut(a.inst, &fb.in, &a.out);
            CHECK_EQ(st, MIYURA_OK);
            if (k <= 45u) {
                CHECK_EQ(step_ut(b.inst, &fb.in, &b.out), MIYURA_OK);
            }
            if (k == 45u) {  // b hands its state to a fresh instance c, which replaces b
                size_t n = 0u, w = 0u;
                CHECK_EQ(miyura_snapshot_size(b.inst, &n), MIYURA_OK);
                std::vector<uint8_t> snap(n);
                CHECK_EQ(miyura_snapshot_save(b.inst, snap.data(), n, &w), MIYURA_OK);
                miyura_destroy(b.inst);
                b.inst = nullptr;
                CHECK_EQ(create_under_test(mb.desc, &b.inst), MIYURA_OK);
                CHECK_EQ(miyura_snapshot_load(b.inst, snap.data(), w), MIYURA_OK);
            }
            if (k > 45u) {
                CHECK_EQ(step_ut(b.inst, &fb.in, &b.out), MIYURA_OK);
                long where = tfw::first_diff(a.cm.data(), b.cm.data(), a.cm.size() * 4u);
                CHECK(where < 0);
                where = tfw::first_diff(a.sb.data(), b.sb.data(), a.sb.size() * 4u);
                CHECK(where < 0);
            }
            record_frame(rec, a, st, k, snap_frame(k));
        }
    }});
    // ---- additions (appended; the 18 scenarios above keep their recorded digests) ----

    // Root exit: a static capsule wraps the chain root (no collider override, so node 1 is not gated off).
    v.push_back({"root_exit_capsule", [](Recorder& rec) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING, MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ROOT_EXIT, 0);
        mb.chains[0].root_exit_margin = 0.01f;
        mb.colliders.push_back(default_capsule_collider(-1, 0xFFFFFFFFu, 0.0f, 1.03f, 0.0f, 0.0f, 0.85f, 0.0f, 0.05f));
        mb.colliders[0].flags = 0u;
        run_chain_model(rec, mb, 0u);
    }});

    // Surface-mesh binding: positions and area-weighted normals written every frame and recorded.
    v.push_back({"sheet_surface_mesh_out", [](Recorder& rec) {
        std::vector<float> rest;
        std::vector<uint32_t> nf;
        MiyuraSheetDesc sd = ring_sheet(rest, nf, 12u, 5u, 0.14f, 0.02f, 0.07f, MIYURA_SHEET_TOPO_CLOSED_RING);
        sd.binding_mode = MIYURA_SHEET_BIND_SURFACE_MESH;
        sd.flags |= MIYURA_SHEET_FLAG_WRITE_SURFACE_OUT | MIYURA_SHEET_FLAG_REST_SHAPE;
        ModelBuilder mb;
        mb.desc.collider_transform_slot_count = 2u;
        mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.colliders.push_back(default_capsule_collider(1, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.finalize();
        mb.desc.sheet_count = 1u;
        mb.desc.sheets = &sd;
        Rig rig(mb.desc, 0u);
        if (!rig.inst) return;
        uint32_t pc = 0u;
        CHECK_EQ(miyura_read_sheet_debug_mesh(rig.inst, 0u, nullptr, 0u, &pc, nullptr, 0u, nullptr), MIYURA_OK);
        std::vector<float> sp(static_cast<size_t>(pc) * 3u, 0.0f), sn(static_cast<size_t>(pc) * 3u, 0.0f);
        rig.out.sheet_surface_vertex_capacity = pc;
        rig.out.out_sheet_surface_positions_xyz = sp.data();
        rig.out.out_sheet_surface_normals_xyz = sn.data();
        auto pose = [&](uint32_t k, FrameBuilder& fb) {
            fb.roots[0] = hips_pose(k, 1.0f);
            fb.coll_mats[0] = leg_pose(k, true, 0.95f);
            fb.coll_mats[1] = leg_pose(k, false, 0.95f);
            fb.in.frame_index = k;
            fb.in.flags = MIYURA_FRAME_FLAG_WRITE_SHEET_SURFACE;
            fb.finalize();
        };
        FrameBuilder f0(1u, 2u);
        pose(0u, f0);
        CHECK_EQ(reset_ut(rig.inst, &f0.in, 0u), MIYURA_OK);
        for (uint32_t k = 1u; k <= kFrames; ++k) {
            FrameBuilder fb(1u, 2u);
            pose(k, fb);
            const MiyuraStatus st = step_ut(rig.inst, &fb.in, &rig.out);
            CHECK_EQ(st, MIYURA_OK);
            rec.put_u32(pc);
            rec.put(sp.data(), sp.size());
            rec.put(sn.data(), sn.size());
            record_frame(rec, rig, st, k, snap_frame(k));
        }
        float nlen2 = 0.0f;  // the normals are actually written (non-zero)
        for (size_t i = 0; i + 2u < sn.size(); i += 3u) nlen2 += sn[i] * sn[i] + sn[i + 1u] * sn[i + 1u] + sn[i + 2u] * sn[i + 2u];
        CHECK(nlen2 > 0.0f);
    }});
    return v;
}

struct Result {
    std::string total;
    uint64_t bytes = 0u;
    std::vector<std::string> frames;
    uint64_t hits[8] = {0, 0, 0, 0, 0, 0, 0, 0};
    uint32_t sat_or = 0u;
};

Result run_one(const Scenario& s) {
    Recorder rec;
    s.run(rec);
    Result r;
    r.bytes = rec.bytes;
    r.frames = rec.frame_hex;
    for (int h = 0; h < 8; ++h) r.hits[h] = rec.hits[h];
    r.sat_or = rec.sat_or;
    r.total = rec.total_hex();
    return r;
}

std::string manifest_path() { return std::string(MIYURA_TEST_DATA_DIR) + "/golden_p3_012/golden_p3.txt"; }

bool read_manifest(std::map<std::string, Result>* out) {
    std::ifstream f(manifest_path());
    if (!f) return false;
    std::string line;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        std::string tag, name;
        ss >> tag >> name;
        if (tag == "scenario") {
            Result& r = (*out)[name];
            std::string k;
            uint32_t nf = 0u;
            ss >> k >> nf >> k >> r.bytes >> k >> r.total;
            r.frames.reserve(nf);
        } else if (tag == "frame") {
            uint32_t idx = 0u;
            std::string hx;
            ss >> idx >> hx;
            (*out)[name].frames.push_back(hx);
        }
    }
    return true;
}

bool sha256_file_hex(const std::string& path, std::string* hex) {
    std::ifstream f(path, std::ios::binary);
    if (!f) return false;
    std::vector<uint8_t> buf((std::istreambuf_iterator<char>(f)), std::istreambuf_iterator<char>());
    uint8_t d[32];
    miyura::sha256(buf.data(), buf.size(), d);
    char b[3];
    hex->clear();
    for (int i = 0; i < 32; ++i) {
        std::snprintf(b, sizeof b, "%02x", d[i]);
        *hex += b;
    }
    return true;
}

}  // namespace

// Each scenario twice in one process: the stream must be identical (no hidden state between instances).
TEST(golden_p3_scenarios_repeat_identically) {
    for (const auto& s : scenarios()) {
        const Result a = run_one(s), b = run_one(s);
        CHECK(a.total == b.total);
        if (a.total != b.total) std::printf("  scenario %s differs between two runs\n", s.name);
    }
}

std::string record_path() {
#if defined(_MSC_VER)
    char* v = nullptr;
    size_t n = 0u;
    std::string r;
    if (_dupenv_s(&v, &n, "MIYURA_GOLDEN_P3_RECORD") == 0 && v) r = v;
    std::free(v);
    return r;
#else
    const char* v = std::getenv("MIYURA_GOLDEN_P3_RECORD");
    return v ? v : "";
#endif
}

// The root-exit scenario must actually exercise root exit (hit_counts[MIYURA_HIT_ROOT_EXIT] > 0).
TEST(golden_p3_root_exit_is_exercised) {
    for (const auto& s : scenarios()) {
        if (std::strcmp(s.name, "root_exit_capsule") != 0) continue;
        const Result r = run_one(s);
        CHECK(r.hits[MIYURA_HIT_ROOT_EXIT] > 0u);
        return;
    }
    CHECK(false);
}

void check_manifest(const std::vector<Scenario>& list);

TEST(golden_p3_matches_frozen_manifest) {
    const std::string rec_path = record_path();
    const auto list = scenarios();
    if (rec_path.empty()) {
        check_manifest(list);
        return;
    }
    {
        std::ofstream f(rec_path, std::ios::binary);
        CHECK(static_cast<bool>(f));
        f << "# Miyura 0.1.2 golden (profile 3 candidate, core ABI 2.0). Recorded by myr_test_golden_p3_012.\n";
        f << "# scenario <name> frames <n> bytes <stream bytes> sha256 <whole stream>\n";
        f << "# frame <name> <k> <first 16 hex of SHA-256 of frame k's stream>\n";
        for (const auto& s : list) {
            const Result r = run_one(s);
            f << "# " << s.name << " coverage: hits";
            for (int h = 0; h < 8; ++h) f << " " << r.hits[h];
            f << " saturation_or 0x" << std::hex << r.sat_or << std::dec << "\n";
            f << "scenario " << s.name << " frames " << r.frames.size() << " bytes " << r.bytes << " sha256 " << r.total
              << "\n";
            for (size_t i = 0; i < r.frames.size(); ++i) f << "frame " << s.name << " " << (i + 1u) << " " << r.frames[i] << "\n";
        }
        std::printf("  recorded %zu scenarios to %s\n", list.size(), rec_path.c_str());
    }
}

// a 2.0 caller that was not recompiled (descriptor abi_minor 0) gets the same streams.
TEST(golden_p3_matches_manifest_with_desc_minor_0) {
    g_mode = CreateMode{};
    g_mode.desc_minor = 0;
    check_manifest(scenarios());
    g_mode = CreateMode{};
}

// create_ex with profile 3, REFERENCE and no extensions is the 2.0 create, so the golden data holds through it as well
TEST(golden_p3_matches_manifest_via_create_ex) {
    g_mode = CreateMode{};
    g_mode.via_create_ex = true;
    check_manifest(scenarios());
    g_mode = CreateMode{};
}

void check_manifest(const std::vector<Scenario>& list) {
    // manifest integrity (SHA256SUMS lists it)
    {
        const std::string dir = std::string(MIYURA_TEST_DATA_DIR) + "/golden_p3_012";
        std::ifstream sums(dir + "/SHA256SUMS");
        CHECK(static_cast<bool>(sums));
        std::string want, fname, have;
        sums >> want >> fname;
        if (!fname.empty() && fname[0] == '*') fname.erase(0, 1);
        CHECK(fname == "golden_p3.txt");
        CHECK(sha256_file_hex(dir + "/" + fname, &have));
        CHECK(have == want);
    }
    std::map<std::string, Result> golden;
    CHECK(read_manifest(&golden));
    CHECK_EQ(golden.size(), list.size());
    for (const auto& s : list) {
        auto it = golden.find(s.name);
        CHECK(it != golden.end());
        if (it == golden.end()) {
            std::printf("  scenario %s missing from manifest\n", s.name);
            continue;
        }
        const Result r = run_one(s);
        const bool same = r.total == it->second.total && r.bytes == it->second.bytes;
        CHECK(same);
        if (!same) {
            size_t first = 0u;
            while (first < r.frames.size() && first < it->second.frames.size() && r.frames[first] == it->second.frames[first])
                ++first;
            std::printf("  scenario %s: sha %s (golden %s), bytes %llu (golden %llu), first differing frame %zu\n", s.name,
                        r.total.c_str(), it->second.total.c_str(), static_cast<unsigned long long>(r.bytes),
                        static_cast<unsigned long long>(it->second.bytes), first + 1u);
        }
    }
}

// =====================================================================================================================
// the absorbed capabilities of are consumed, the fields are not.
// Every comparison runs a golden scenario twice in this process, once as recorded and once with exactly one change,
// and compares the whole stream (statuses, outputs, debug particles, stats, persistent state; snapshots without the
// header and trailer, which carry the model digest).
// =====================================================================================================================
namespace {

using DescFn = std::function<void(DescEdit&)>;
using FrameFn = std::function<void(FrameEdit&)>;

Result run_edited(const char* scenario, const DescFn& d, const FrameFn& f) {
    g_mode = CreateMode{};
    g_mode.payload_only = true;
    g_mode.edit_desc = d;
    g_mode.edit_frame = f;
    Result r;
    bool found = false;
    for (const auto& s : scenarios()) {
        if (std::strcmp(s.name, scenario) != 0) continue;
        r = run_one(s);
        found = true;
    }
    CHECK(found);
    g_mode = CreateMode{};
    return r;
}

struct Probe {
    const char* item;      // row / field
    const char* scenario;  // golden scenario
    DescFn base_desc;      // optional: applied to both runs (a variant of the scenario)
    FrameFn base_frame;
    DescFn desc;           // the single change
    FrameFn frame;
};

DescFn both(const DescFn& a, const DescFn& b) {
    if (!a) return b;
    if (!b) return a;
    return [a, b](DescEdit& e) { a(e); b(e); };
}
FrameFn both(const FrameFn& a, const FrameFn& b) {
    if (!a) return b;
    if (!b) return a;
    return [a, b](FrameEdit& e) { a(e); b(e); };
}

// Runs base and base + change; returns whether the stream changed. Both runs must keep every status OK (the
// scenarios CHECK that themselves).
bool stream_changes(const Probe& p, Result* base_out = nullptr) {
    const Result a = run_edited(p.scenario, p.base_desc, p.base_frame);
    const Result b = run_edited(p.scenario, both(p.base_desc, p.desc), both(p.base_frame, p.frame));
    if (base_out) *base_out = a;
    return a.total != b.total;
}

std::vector<Probe> absorbed_probes() {
    std::vector<Probe> v;
    auto node3 = [](std::function<void(MiyuraChainNodeDesc&)> f) { return [f](DescEdit& e) { f(e.nodes[0][3]); }; };
    // X1
    v.push_back({"X1 stiffness_mul", "spring_chain_limits", nullptr, nullptr, node3([](MiyuraChainNodeDesc& n) { n.stiffness_mul *= 1.25f; }), nullptr});
    v.push_back({"X1 damping_mul", "spring_chain_limits", nullptr, nullptr, node3([](MiyuraChainNodeDesc& n) { n.damping_mul *= 1.25f; }), nullptr});
    v.push_back({"X1 gravity_mul", "spring_chain_limits", nullptr, nullptr, node3([](MiyuraChainNodeDesc& n) { n.gravity_mul = 0.5f; }), nullptr});
    // X4: the shapes of colliders_ccd_kinds, then friction, near barrier, swept CCD, degenerate normal
    const char* shape[5] = {"X4 capsule radius", "X4 capsule (slot 1) radius", "X4 tapered capsule radius",
                            "X4 ellipsoid radius", "X4 OBB half extent"};
    for (int k = 0; k < 5; ++k) {
        if (k == 2) continue;  // the tapered capsule of the golden set is never reached by a node: see the variant below
        v.push_back({shape[k], "colliders_ccd_kinds", nullptr, nullptr, [k](DescEdit& e) { e.colliders[static_cast<size_t>(k)].radii[0] *= 1.25f; }, nullptr});
    }
    // the leg capsule (slot 0, hit every stride) made tapered in both runs; then each end radius
    const DescFn tapered = [](DescEdit& e) { e.colliders[0].kind = MIYURA_COLLIDER_TAPERED_CAPSULE; e.colliders[0].radii[1] = 0.035f; };
    v.push_back({shape[2], "colliders_ccd_kinds", tapered, nullptr, [](DescEdit& e) { e.colliders[0].radii[0] *= 1.25f; }, nullptr});
    v.push_back({"X4 tapered capsule end radius", "colliders_ccd_kinds", tapered, nullptr, [](DescEdit& e) { e.colliders[0].radii[1] *= 1.25f; }, nullptr});
    v.push_back({"X4 half-space offset", "colliders_ccd_kinds", nullptr, nullptr, [](DescEdit& e) { e.colliders[5].p0[1] += 0.03f; }, nullptr});
    v.push_back({"X4 half-space one_sided_margin", "colliders_ccd_kinds", nullptr, nullptr, [](DescEdit& e) { e.colliders[5].one_sided_margin += 0.02f; }, nullptr});
    // The golden set has no plain sphere: the ellipsoid of colliders_ccd_kinds becomes a sphere in both runs
    v.push_back({"X4 sphere radius", "colliders_ccd_kinds",
                 [](DescEdit& e) { e.colliders[3].kind = MIYURA_COLLIDER_SPHERE; e.colliders[3].radii[1] = e.colliders[3].radii[2] = 0.0f; }, nullptr,
                 [](DescEdit& e) { e.colliders[3].radii[0] *= 1.25f; }, nullptr});
    v.push_back({"X4 surface_friction", "colliders_ccd_kinds", nullptr, nullptr, [](DescEdit& e) { e.colliders[0].surface_friction = 0.6f; e.colliders[1].surface_friction = 0.6f; }, nullptr});
    v.push_back({"X4 barrier_width", "colliders_ccd_kinds", nullptr, nullptr, [](DescEdit& e) { e.colliders[0].barrier_width = 0.02f; }, nullptr});
    v.push_back({"X4 barrier_stiffness", "colliders_ccd_kinds", nullptr, nullptr, [](DescEdit& e) { e.colliders[0].barrier_stiffness = 0.9f; }, nullptr});
    v.push_back({"X4 swept CCD (capsules)", "colliders_ccd_kinds", nullptr, nullptr,
                 [](DescEdit& e) { e.colliders[0].flags &= ~MIYURA_COLL_FLAG_SWEPT_CCD; e.colliders[1].flags &= ~MIYURA_COLL_FLAG_SWEPT_CCD; }, nullptr});
    // root_exit_capsule hangs the chain on the capsule axis, so the normal is degenerate and outward_hint is used
    v.push_back({"X4 degenerate normal: outward_hint", "root_exit_capsule", nullptr, nullptr,
                 [](DescEdit& e) { e.colliders[0].outward_hint[0] = 1.0f; e.colliders[0].outward_hint[1] = 0.0f; e.colliders[0].outward_hint[2] = 0.0f; }, nullptr});
    // X5
    v.push_back({"X5 root_linear_inertia_scale", "inertial_pendulum", nullptr, nullptr, [](DescEdit& e) { e.chains[0].root_linear_inertia_scale = 0.6f; }, nullptr});
    v.push_back({"X5 root_angular_inertia_scale", "inertial_pendulum", nullptr, nullptr, [](DescEdit& e) { e.chains[0].root_angular_inertia_scale = 0.4f; }, nullptr});
    v.push_back({"X5 per-frame linear inertia override", "lifecycle_controls", nullptr, nullptr, nullptr,
                 [](FrameEdit& f) { if (f.in.flags & MIYURA_FRAME_FLAG_OVERRIDE_LINEAR_INERTIA) f.in.override_linear_inertia_scale = 0.5f; }});
    v.push_back({"X5 relative damping", "relative_damping", nullptr, nullptr, [](DescEdit& e) { e.chains[0].flags &= ~MIYURA_CHAIN_FLAG_RELATIVE_DAMPING; }, nullptr});
    // X6
    v.push_back({"X6 model gravity vector", "spring_chain_limits", nullptr, nullptr, [](DescEdit& e) { e.desc.gravity_mps2[0] = 1.0f; }, nullptr});
    v.push_back({"X6 chain gravity_scale", "spring_chain_limits", nullptr, nullptr, [](DescEdit& e) { e.chains[0].gravity_scale *= 0.8f; }, nullptr});
    // X7: each of the four limits on every node, and the softness
    const char* cone[4] = {"X7 cone_limit_pos_x", "X7 cone_limit_neg_x", "X7 cone_limit_pos_z", "X7 cone_limit_neg_z"};
    for (int k = 0; k < 4; ++k)
        v.push_back({cone[k], "spring_chain_limits", nullptr, nullptr, [k](DescEdit& e) {
                         for (auto& n : e.nodes[0]) {
                             float* l[4] = {&n.cone_limit_pos_x, &n.cone_limit_neg_x, &n.cone_limit_pos_z, &n.cone_limit_neg_z};
                             *l[k] *= 0.5f;
                         }
                     }, nullptr});
    v.push_back({"X7 angle_limit_softness", "spring_chain_limits", nullptr, nullptr, [](DescEdit& e) { e.chains[0].angle_limit_softness = 0.3f; }, nullptr});
    // X10: target position, per-node override; without the override, target weight and the
    // chain's pin_blend_weight
    v.push_back({"X10 pin target position", "lifecycle_controls", nullptr, nullptr, nullptr,
                 [](FrameEdit& f) { for (auto& p : f.pins) p.target_pos[0] += 0.05f; }});
    v.push_back({"X10 per-node weight override", "lifecycle_controls", nullptr, nullptr, nullptr,
                 [](FrameEdit& f) { for (auto& w : f.chain_pinw) if (w != 0.0f) w = 0.3f; }});
    const FrameFn no_override = [](FrameEdit& f) { f.drop_chain_pinw = true; };
    v.push_back({"X10 target weight (no override)", "lifecycle_controls", nullptr, no_override, nullptr,
                 [](FrameEdit& f) { for (auto& p : f.pins) p.weight = 0.3f; }});
    v.push_back({"X10 pin_blend_weight (no override)", "lifecycle_controls", nullptr, no_override,
                 [](DescEdit& e) { e.chains[0].pin_blend_weight = 0.9f; }, nullptr});
    // X11: side-history direction, root exit margin
    // the direction is only the degenerate-normal fallback: root_exit_capsule (chain on the
    // capsule axis, no outward_hint) with SIDE_HISTORY and, since only CCD push-backs update the side sign, SWEPT_CCD
    // set in both runs
    v.push_back({"X11 side_history_normal", "root_exit_capsule",
                 [](DescEdit& e) {
                     e.chains[0].flags |= MIYURA_CHAIN_FLAG_SIDE_HISTORY;
                     e.chains[0].side_history_normal[2] = 1.0f;
                     e.colliders[0].flags |= MIYURA_COLL_FLAG_SWEPT_CCD;
                 }, nullptr,
                 [](DescEdit& e) { e.chains[0].side_history_normal[0] = 1.0f; e.chains[0].side_history_normal[2] = 0.0f; }, nullptr});
    v.push_back({"X11 root_exit_margin", "root_exit_capsule", nullptr, nullptr, [](DescEdit& e) { e.chains[0].root_exit_margin += 0.01f; }, nullptr});
    return v;
}

// fields: valid-domain changes that must leave the whole stream unchanged while the model digest moves.
std::vector<Probe> inert_probes() {
    std::vector<Probe> v;
    v.push_back({"chain ref_frame_slot -1 -> 0", "spring_chain_limits", nullptr, nullptr, [](DescEdit& e) { e.chains[0].ref_frame_slot = 0; }, nullptr});
    v.push_back({"chain ref_frame_inertia_blend -> 0.5", "spring_chain_limits", nullptr, nullptr, [](DescEdit& e) { e.chains[0].ref_frame_inertia_blend = 0.5f; }, nullptr});
    v.push_back({"chain side_history_threshold", "root_exit_side_history", nullptr, nullptr, [](DescEdit& e) { e.chains[0].side_history_threshold = 0.07f; }, nullptr});
    v.push_back({"collider DYNAMIC_TRANSFORM cleared (slot >= 0)", "colliders_ccd_kinds", nullptr, nullptr,
                 [](DescEdit& e) { e.colliders[0].flags &= ~MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM; e.colliders[1].flags &= ~MIYURA_COLL_FLAG_DYNAMIC_TRANSFORM; }, nullptr});
    v.push_back({"collider ONE_SIDED_GUARD set", "colliders_ccd_kinds", nullptr, nullptr,
                 [](DescEdit& e) { for (auto& c : e.colliders) c.flags |= MIYURA_COLL_FLAG_ONE_SIDED_GUARD; }, nullptr});
    v.push_back({"sheet WRITE_SURFACE_OUT set", "sheet_closed_ring", nullptr, nullptr, [](DescEdit& e) { e.sheets[0].flags |= MIYURA_SHEET_FLAG_WRITE_SURFACE_OUT; }, nullptr});
    v.push_back({"sheet WRITE_SURFACE_OUT cleared", "sheet_surface_mesh_out", nullptr, nullptr, [](DescEdit& e) { e.sheets[0].flags &= ~MIYURA_SHEET_FLAG_WRITE_SURFACE_OUT; }, nullptr});
    v.push_back({"sheet ref_frame_slot -1 -> 0", "sheet_closed_ring", nullptr, nullptr, [](DescEdit& e) { e.sheets[0].ref_frame_slot = 0; }, nullptr});
    v.push_back({"sheet ref_frame_inertia_blend -> 1", "sheet_closed_ring", nullptr, nullptr, [](DescEdit& e) { e.sheets[0].ref_frame_inertia_blend = 1.0f; }, nullptr});
    v.push_back({"frame_index + 1000", "lifecycle_controls", nullptr, nullptr, nullptr, [](FrameEdit& f) { f.in.frame_index += 1000u; }});
    return v;
}

// model_v2 of the scenario's descriptor with and without the change (through the descriptor hook only)
bool model_digest_moves(const Probe& p) {
    std::vector<MiyuraModelDesc> seen;
    uint8_t d[2][32];
    for (int k = 0; k < 2; ++k) {
        g_mode = CreateMode{};
        g_mode.edit_desc = [&, k](DescEdit& e) {
            if (p.base_desc) p.base_desc(e);
            if (k == 1 && p.desc) p.desc(e);
            const MiyuraModelDesc& md = e.finish();
            MiyuraCreateInfo ci{};
            ci.struct_size = sizeof ci;
            ci.profile_version = MIYURA_PROFILE_VERSION_3;
            ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
            ci.model = &md;
            MiyuraDigestSet ds{};
            ds.struct_size = sizeof ds;
            CHECK_EQ(miyura_compute_digests(&ci, &ds, nullptr), MIYURA_OK);
            std::memcpy(d[k], ds.model_v2, 32);
        };
        Recorder rec;
        for (const auto& s : scenarios())
            if (std::strcmp(s.name, p.scenario) == 0) {
                s.run(rec);
                break;
            }
    }
    g_mode = CreateMode{};
    return std::memcmp(d[0], d[1], 32) != 0;
}

}  // namespace

TEST(r1_1_10_2_absorbed_parameters_are_consumed) {
    int unconsumed = 0;
    for (const auto& p : absorbed_probes()) {
        const bool moved = stream_changes(p);
        CHECK(moved);
        if (!moved) {
            ++unconsumed;
            std::printf("  not consumed: %s (%s)\n", p.item, p.scenario);
        }
    }
    CHECK_EQ(unconsumed, 0);
}

TEST(r1_1_10_2_p3_89_fields_change_nothing_but_the_digest) {
    for (const auto& p : inert_probes()) {
        const bool moved = stream_changes(p);
        CHECK(!moved);
        if (moved) std::printf("  P3-89 field changed the run: %s (%s)\n", p.item, p.scenario);
        if (p.desc) {
            const bool dg = model_digest_moves(p);
            CHECK(dg);
            if (!dg) std::printf("  model digest did not move: %s\n", p.item);
        }
    }
}

// ref_frame_slot in {-1, valid} x ref_frame_inertia_blend in {0, 1}, chain and sheet, all equal
TEST(r1_1_10_3_reference_frame_fields_are_isolated) {
    for (const char* scen : {"spring_chain_limits", "lifecycle_controls", "sheet_closed_ring", "dual_solver_guard"}) {
        std::string first;
        for (int32_t slot : {-1, 0})
            for (float blend : {0.0f, 1.0f}) {
                const Result r = run_edited(scen, [slot, blend](DescEdit& e) {
                    for (auto& c : e.chains) {
                        c.ref_frame_slot = slot;
                        c.ref_frame_inertia_blend = blend;
                    }
                    for (auto& s : e.sheets) {
                        s.ref_frame_slot = slot;
                        s.ref_frame_inertia_blend = blend;
                    }
                }, nullptr);
                if (first.empty()) first = r.total;
                CHECK(r.total == first);
                if (r.total != first) std::printf("  %s: slot %d blend %g differs\n", scen, slot, static_cast<double>(blend));
            }
    }
}

// =====================================================================================================================
// supplementary vectors. Recorded once at the build in
// tests/data/golden_p3_r1x/golden_p3_r1x.txt and checked on both compilers; each scenario also asserts that the path it
// is there for is taken. Record: MIYURA_GOLDEN_P3_R1X_RECORD=<path>.
// =====================================================================================================================
namespace {

void run_sheet_model(Recorder& rec, MiyuraSheetDesc& sd, ModelBuilder& mb, uint32_t coll_slots,
                     const std::function<void(uint32_t, FrameBuilder&)>& tweak) {
    mb.finalize();
    mb.desc.sheet_count = 1u;
    mb.desc.sheets = &sd;
    Rig rig(mb.desc, mb.total_chain_nodes());
    if (!rig.inst) return;
    auto pose = [&](uint32_t k, FrameBuilder& fb) {
        for (size_t r = 0; r < fb.roots.size(); ++r) fb.roots[r] = hips_pose(k, 1.0f);
        for (uint32_t c = 0; c < coll_slots; ++c) fb.coll_mats[c] = leg_pose(k, (c & 1u) == 0u, 0.95f);
        fb.in.frame_index = k;
        if (tweak) tweak(k, fb);
        fb.finalize();
    };
    FrameBuilder f0(mb.desc.root_transform_slot_count, coll_slots);
    pose(0u, f0);
    CHECK_EQ(reset_ut(rig.inst, &f0.in, 0u), MIYURA_OK);
    for (uint32_t k = 1u; k <= kFrames; ++k) {
        FrameBuilder fb(mb.desc.root_transform_slot_count, coll_slots);
        pose(k, fb);
        const MiyuraStatus st = step_ut(rig.inst, &fb.in, &rig.out);
        CHECK_EQ(st, MIYURA_OK);
        record_frame(rec, rig, st, k, snap_frame(k));
    }
}

void catchup(Recorder& rec, bool clamp) {
    ModelBuilder mb;
    add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING, MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ANGLE_LIMIT, 0);
    mb.time_cfg.policy = MIYURA_TIME_POLICY_SUBSTEP_FIXED;
    mb.time_cfg.max_substeps = 2u;
    mb.time_cfg.fixed_dt_seconds = 1.0f / 120.0f;
    mb.time_cfg.flags = clamp ? MIYURA_TIME_FLAG_CATCHUP_CLAMP : 0u;
    run_chain_model(rec, mb, 0u, [](uint32_t k, FrameBuilder& fb) {
        fb.in.dt_seconds = (k % 9u == 4u) ? (1.0f / 24.0f) : (1.0f / 60.0f);  // 5 substeps owed, 2 allowed
    });
}

std::vector<Scenario> r1x_scenarios() {
    std::vector<Scenario> v;
    // cloth touching the ground: an open panel whose lower rows reach a raised ground plane, legs pushing through it
    v.push_back({"r1x_sheet_ground_touch", [](Recorder& rec) {
        std::vector<float> rest;
        std::vector<uint32_t> nf;
        MiyuraSheetDesc sd = ring_sheet(rest, nf, 7u, 8u, 0.12f, 0.0f, 0.07f, MIYURA_SHEET_TOPO_OPEN_GRID);
        sd.flags |= MIYURA_SHEET_FLAG_GROUND | MIYURA_SHEET_FLAG_REST_SHAPE;
        ModelBuilder mb;
        mb.desc.collider_transform_slot_count = 2u;
        mb.colliders.push_back(default_capsule_collider(0, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.colliders.push_back(default_capsule_collider(1, 0xFFFFFFFFu, 0.0f, 0.0f, 0.0f, 0.0f, -0.45f, 0.0f, 0.06f));
        mb.ground.flags = MIYURA_GROUND_FLAG_ENABLED | MIYURA_GROUND_FLAG_TANGENT_FRICTION;
        mb.ground.offset = 0.62f;
        mb.ground.margin = 0.004f;
        mb.ground.stiffness_scale = 1.0f;
        run_sheet_model(rec, sd, mb, 2u, [](uint32_t k, FrameBuilder& fb) {
            if (k >= 60u && k < 70u) fb.roots[0].m[7] -= 0.08f;  // crouch into the ground
        });
    }});
    // chain wind with DIRECT_SPRING and a low speed cap that the gusts exceed
    v.push_back({"r1x_spring_wind_speed_cap", [](Recorder& rec) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING,
                         MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_WIND | MIYURA_CHAIN_FLAG_AERO_DRAG |
                             MIYURA_CHAIN_FLAG_SPEED_CAP | MIYURA_CHAIN_FLAG_ANGLE_LIMIT, 0, 10u);
        mb.chains[0].aero_drag = 1.2f;
        mb.chains[0].wind_response = 2.0f;
        mb.chains[0].max_speed_mps = 0.6f;
        run_chain_model(rec, mb, 0u, [](uint32_t k, FrameBuilder& fb) {
            fb.has_wind = true;
            fb.wind.flags = MIYURA_WIND_FLAG_ENABLED | MIYURA_WIND_FLAG_GUST;
            fb.wind.base_velocity_mps[0] = 6.0f;
            fb.wind.gust_amplitude_mps = 4.0f;
            fb.wind.gust_freq_hz = 1.3f;
            fb.in.sim_time_seconds = static_cast<double>(k) / 60.0;
        });
    }});
    // pin blending: chain 0 by target weight x pin_blend_weight, chain 1 by the per-node override
    v.push_back({"r1x_pin_blend_mix", [](Recorder& rec) {
        ModelBuilder mb;
        mb.desc.root_transform_slot_count = 2u;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING, MIYURA_CHAIN_FLAG_GRAVITY, 0, 8u);
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_INERTIAL_PENDULUM, MIYURA_CHAIN_FLAG_GRAVITY, 1, 6u);
        for (uint32_t i = 4u; i < 8u; ++i) mb.nodes[0][i].flags |= MIYURA_NODE_FLAG_ALLOW_PIN_BLEND;
        for (uint32_t i = 3u; i < 6u; ++i) mb.nodes[1][i].flags |= MIYURA_NODE_FLAG_ALLOW_PIN_BLEND;
        mb.chains[0].pin_blend_weight = 0.7f;
        mb.chains[1].pin_blend_weight = 0.4f;
        auto pinw = std::make_shared<std::vector<float>>(14u, 0.0f);
        run_chain_model(rec, mb, 0u, [pinw](uint32_t k, FrameBuilder& fb) {
            auto pin = [&](uint32_t body, uint32_t node, float w) {
                MiyuraPinTarget pt{};
                pt.struct_size = sizeof pt;
                pt.body_kind = MIYURA_BODY_KIND_CHAIN;
                pt.body_index = body;
                pt.node_index = node;
                pt.target_pos[0] = fb.roots[body].m[3] + 0.12f - 0.01f * static_cast<float>(node);
                pt.target_pos[1] = 0.70f + 0.002f * static_cast<float>(k % 20u);
                pt.target_pos[2] = fb.roots[body].m[11] + 0.08f;
                pt.weight = w;
                fb.pins.push_back(pt);
            };
            if (k >= 10u && k < 70u) {
                pin(0u, 7u, 0.25f + 0.01f * static_cast<float>(k % 50u));
                pin(0u, 5u, 1.0f);
            }
            if (k >= 30u && k < 80u) {
                pin(1u, 5u, 0.9f);
                std::fill(pinw->begin(), pinw->end(), 0.0f);
                (*pinw)[8u + 5u] = 0.35f;
                (*pinw)[7u] = 0.5f;
                fb.in.chain_pin_weights_override = pinw->data();
            }
        });
    }});
    // reset-to-pose (single and back to back), pause while the root travels far, resume, skip
    v.push_back({"r1x_reset_pose_pause_resume", [](Recorder& rec) {
        ModelBuilder mb;
        add_spring_chain(mb, MIYURA_CHAIN_PROFILE_DIRECT_SPRING, MIYURA_CHAIN_FLAG_GRAVITY | MIYURA_CHAIN_FLAG_ANGLE_LIMIT, 0);
        run_chain_model(rec, mb, 0u, [](uint32_t k, FrameBuilder& fb) {
            uint32_t fl = 0u;
            if (k >= 20u && k < 30u) {
                fl |= MIYURA_FRAME_FLAG_PAUSE;
                fb.roots[0].m[3] += 0.04f * static_cast<float>(k - 19u);  // the root keeps moving while paused
            }
            if (k == 30u) fb.roots[0].m[3] += 0.4f;
            if (k == 40u || k == 55u || k == 56u) fl |= MIYURA_FRAME_FLAG_RESET_TO_POSE;
            if (k == 72u) fl |= MIYURA_FRAME_FLAG_SKIP_SOLVE;
            if (k % 10u == 0u) fl |= MIYURA_FRAME_FLAG_DIAG_RESIDUALS;
            fb.in.flags = fl;
        }, 3u);
    }});
    v.push_back({"r1x_catchup_clamp_drop", [](Recorder& rec) { catchup(rec, true); }});
    v.push_back({"r1x_catchup_no_clamp", [](Recorder& rec) { catchup(rec, false); }});
    return v;
}

std::string r1x_manifest_path() { return std::string(MIYURA_TEST_DATA_DIR) + "/golden_p3_r1x/golden_p3_r1x.txt"; }

std::string r1x_record_path() {
#if defined(_MSC_VER)
    char* v = nullptr;
    size_t n = 0u;
    std::string r;
    if (_dupenv_s(&v, &n, "MIYURA_GOLDEN_P3_R1X_RECORD") == 0 && v) r = v;
    std::free(v);
    return r;
#else
    const char* v = std::getenv("MIYURA_GOLDEN_P3_R1X_RECORD");
    return v ? v : "";
#endif
}

}  // namespace

TEST(r1_1_10_4_supplementary_vectors) {
    g_mode = CreateMode{};
    std::map<std::string, Result> got;
    for (const auto& s : r1x_scenarios()) got[s.name] = run_one(s);
    // the paths each vector is there for
    CHECK(got["r1x_sheet_ground_touch"].hits[MIYURA_HIT_GROUND] > 0u);
    CHECK(got["r1x_spring_wind_speed_cap"].hits[MIYURA_HIT_SPEED_CAP] > 0u);
    CHECK(got["r1x_catchup_clamp_drop"].sat_or & MIYURA_SAT_MAX_SUBSTEPS);
    CHECK(got["r1x_catchup_clamp_drop"].total != got["r1x_catchup_no_clamp"].total);
    {  // the pins are blended in: the same vector without pin targets differs
        g_mode.edit_frame = [](FrameEdit& fe) { fe.pins.clear(); };
        for (const auto& s : r1x_scenarios())
            if (std::strcmp(s.name, "r1x_pin_blend_mix") == 0) CHECK(run_one(s).total != got["r1x_pin_blend_mix"].total);
        g_mode = CreateMode{};
    }
    const std::string rec_path = r1x_record_path();
    if (!rec_path.empty()) {
        std::ofstream f(rec_path, std::ios::binary);
        CHECK(static_cast<bool>(f));
        f << "# Miyura 0.1.2 supplementary vectors.\n";
        f << "# Recorded by myr_test_golden_p3_012 (r1_1_10_4_supplementary_vectors).\n";
        f << "# scenario <name> frames <n> bytes <stream bytes> sha256 <whole stream>\n";
        for (const auto& kv : got) {
            f << "# " << kv.first << " coverage: hits";
            for (int h = 0; h < 8; ++h) f << " " << kv.second.hits[h];
            f << " saturation_or 0x" << std::hex << kv.second.sat_or << std::dec << "\n";
            f << "scenario " << kv.first << " frames " << kv.second.frames.size() << " bytes " << kv.second.bytes << " sha256 "
              << kv.second.total << "\n";
        }
        std::printf("  recorded %zu supplementary vectors to %s\n", got.size(), rec_path.c_str());
        return;
    }
    std::ifstream f(r1x_manifest_path());
    CHECK(static_cast<bool>(f));
    std::string line;
    size_t seen = 0u;
    while (std::getline(f, line)) {
        if (line.empty() || line[0] == '#') continue;
        std::istringstream ss(line);
        std::string tag, name, k, total;
        uint64_t nf = 0u, bytes = 0u;
        ss >> tag >> name >> k >> nf >> k >> bytes >> k >> total;
        if (tag != "scenario") continue;
        ++seen;
        auto it = got.find(name);
        CHECK(it != got.end());
        if (it == got.end()) continue;
        const bool same = it->second.total == total && it->second.bytes == bytes;
        CHECK(same);
        if (!same) std::printf("  %s: sha %s (manifest %s)\n", name.c_str(), it->second.total.c_str(), total.c_str());
    }
    CHECK_EQ(seen, got.size());
}

// =====================================================================================================================
// an instance with any one empty fixture selected (each E-* fixture alone, which hooks one
// of the 13 points, and REC with no sink, which hooks all of them) gives the same outputs, debug particles, stats and
// base persistent state as an instance with none. E-BX1 and E-BX2 switch the instance to the phase order, so
// they also show that the phase order equals the chain-first order.
// =====================================================================================================================
TEST(r2_empty_fixtures_leave_g_b_unchanged) {
    const auto list = scenarios();
    g_mode = CreateMode{};
    g_mode.base_only = true;
    std::vector<std::string> ref;
    for (const auto& s : list) ref.push_back(run_one(s).total);
    std::vector<uint32_t> ids;
    for (uint32_t h = 0; h < 13u; ++h) ids.push_back(miyura::xtest::kE0 + h);
    ids.push_back(miyura::xtest::kRec);
    for (uint32_t id : ids) {
        g_mode.ext_ids = {id};
        for (size_t i = 0; i < list.size(); ++i) {
            const Result r = run_one(list[i]);
            CHECK(r.total == ref[i]);
            if (r.total != ref[i]) std::printf("  fixture 0x%08x changes scenario %s\n", id, list[i].name);
        }
    }
    g_mode = CreateMode{};
}

TFW_MAIN()
