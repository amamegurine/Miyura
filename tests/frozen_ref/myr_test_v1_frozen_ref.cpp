// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <string>
#include <vector>

#include "core/myr_sha256.h"
#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

const uint32_t NONE = MIYURA_BONE_ID_NONE;

float wave(int i, int period) {
    float ph = static_cast<float>(i % period) / static_cast<float>(period);
    float x = 2.0f * ph - 1.0f;
    float a = x < 0.0f ? -x : x;
    return 4.0f * x * (1.0f - a);
}

MiyuraMat4x4 rot_z_t(float t, float tx, float ty, float tz) {
    MiyuraMat4x4 m = mat_translate(tx, ty, tz);
    float d = 1.0f + t * t;
    float c = (1.0f - t * t) / d, s = (2.0f * t) / d;
    m.m[0] = c; m.m[1] = -s;
    m.m[4] = s; m.m[5] = c;
    return m;
}

MiyuraVec3 v3(float x, float y, float z) { return MiyuraVec3{x, y, z}; }

MiyuraStaticCollider scol(uint32_t type, uint32_t ba, uint32_t bb, float r, MiyuraVec3 a, MiyuraVec3 b) {
    MiyuraStaticCollider c{};
    c.type = type;
    c.bone_id_a = ba;
    c.bone_id_b = bb;
    c.radius = r;
    c.point_a = a;
    c.point_b = b;
    return c;
}

struct Spec {
    const char* name;
    uint32_t profile;
    uint32_t run_mode;
    uint32_t policy;
    int frames;
};

const Spec kSpecs[] = {
    {"p2_manual_ref", MIYURA_PROFILE_VERSION_2, MIYURA_RUN_MODE_REFERENCE, MIYURA_TIME_POLICY_MANUAL_ONLY, 180},
    {"p2_substep_ref", MIYURA_PROFILE_VERSION_2, MIYURA_RUN_MODE_REFERENCE, MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP, 160},
    {"p2_manual_fast", MIYURA_PROFILE_VERSION_2, MIYURA_RUN_MODE_FAST, MIYURA_TIME_POLICY_MANUAL_ONLY, 120},
    {"p1_manual_ref", MIYURA_PROFILE_VERSION_1, MIYURA_RUN_MODE_REFERENCE, MIYURA_TIME_POLICY_MANUAL_ONLY, 180},
    {"p1_manual_fast", MIYURA_PROFILE_VERSION_1, MIYURA_RUN_MODE_FAST, MIYURA_TIME_POLICY_MANUAL_ONLY, 120},
};

struct Scene {
    Model m;
    std::vector<MiyuraChainDescEx> ex;
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};

    explicit Scene(const Spec& s) {
        m = hanging_chain(6, 0.1f);
        m.add_chain(4, 0.12f);
        for (auto& ch : m.chains) ch.wind_coeff = 1.0f;
        m.prim[0].push_back(scol(MIYURA_COLLIDER_SPHERE, 7, NONE, 0.05f, v3(0, 0, 0), v3(0, 0, 0)));
        m.prim[0].push_back(scol(MIYURA_COLLIDER_CAPSULE, 8, 9, 0.03f, v3(0, 0, 0), v3(0, 0, 0)));
        m.prim[1].push_back(scol(MIYURA_COLLIDER_PLANE, 10, NONE, 0.0f, v3(0, 0, 0), v3(0, 0, 1)));
        m.finalize();
        ex.resize(m.chains.size());
        for (size_t c = 0; c < ex.size(); ++c) {
            std::memset(&ex[c], 0, sizeof ex[c]);
            ex[c].base = m.chains[c];
            ex[c].base.struct_size = sizeof(MiyuraChainDescEx);
            ex[c].retention_k = s.profile == MIYURA_PROFILE_VERSION_2 ? (c == 0 ? 200u : 96u) : 0u;
        }
        desc = m.desc;
        desc.chains = reinterpret_cast<const MiyuraChainDesc*>(ex.data());
        cfg = m.cfg;
        cfg.model = &desc;
        cfg.profile_version = s.profile;
        cfg.run_mode = s.run_mode;
        MiyuraTimeAdapterConfig& t = cfg.time_adapter;
        t.policy = s.policy;
        if (s.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP) {
            t.ref_frame_rate_hz = 60.0f;
            t.teleport_distance_threshold = 0.5f;
            t.teleport_angle_threshold_rad = 0.7f;
            t.fixed_step_ref_frames = 1.0f;
            t.max_substeps = 4;
        }
    }
};

float manual_dt(int i) {
    static const float pat[6] = {1.0f, 0.5f, 0.75f, 0.25f, 1.0f, 0.0625f};
    return pat[i % 6];
}
float advance_delta(int i) {
    static const float pat[8] = {1.0f / 60.0f, 1.0f / 30.0f, 1.0f / 45.0f, 1.0f / 144.0f,
                                 1.0f / 20.0f, 0.0f,         1.0f / 60.0f, 1.0f / 90.0f};
    return i == 100 ? 0.2f : pat[i % 8];
}

Frame frame_at(const Scene& sc, int i, float dt) {
    Frame f = make_frame(sc.m, static_cast<uint64_t>(i), dt);
    f.parents[0] = rot_z_t(0.1f * wave(i, 90), 0.05f * wave(i, 70), 1.0f, 0.0f);
    f.parents[1] = rot_z_t(-0.2f * wave(i, 64), 0.3f, 1.0f + 0.02f * wave(i, 50), 0.0f);
    f.in.role_wind = v3(0.1f * wave(i, 40), 0.0f, -0.15f * (0.5f + 0.5f * wave(i, 64)));
    f.bones.push_back(MiyuraBoneTransform{7, mat_translate(0.04f + 0.05f * wave(i, 60), 0.8f, 0.0f)});
    f.bones.push_back(MiyuraBoneTransform{8, mat_translate(-0.06f, 0.62f, 0.0f)});
    f.bones.push_back(MiyuraBoneTransform{9, mat_translate(-0.06f + 0.02f * wave(i, 45), 0.45f, 0.02f)});
    f.bones.push_back(MiyuraBoneTransform{10, mat_translate(0.0f, 0.0f, -0.08f)});
    f.dyn.push_back(MiyuraDynamicCollider{MIYURA_COLLIDER_SPHERE, 0.04f, 0.2f, v3(-0.06f, 0.5f + 0.1f * wave(i, 30), 0.0f), v3(0, 0, 0)});
    f.ctl[0].dynamic_collider_count = 1u;
    f.ctl[0].enable_secondary_env = (i <= 100) ? 1 : 0;
    if (i == 1) {
        f.ctl[0].reset_mode = MIYURA_RESET_POSE_LIST;
        for (uint32_t k = 1; k < 6; ++k) f.poses[0].push_back(MiyuraResetPose{{0.0f, -0.1f * static_cast<float>(k), 0.0f}, {0, 0, 0}});
    }
    f.finalize();
    return f;
}

template <class T>
void fill_from_frame(T* a, const Frame& f) {
    a->struct_size = sizeof *a;
    a->role_wind = f.in.role_wind;
    a->external_parent_count = f.in.external_parent_count;
    a->chain_count = f.in.chain_count;
    a->collision_bone_count = f.in.collision_bone_count;
    a->dynamic_collider_count = f.in.dynamic_collider_count;
    a->external_parent_transforms = f.in.external_parent_transforms;
    a->chains = f.in.chains;
    a->collision_bones = f.in.collision_bones;
    a->dynamic_colliders = f.in.dynamic_colliders;
}

struct Run {
    miyura::Sha256 h;
    bool resumed_ok = true;
    uint32_t calls = 0, snapshots = 0, not_ok = 0;
};

void hash_status(Run& r, MiyuraStatus st) {
    r.h.i32(static_cast<int32_t>(st));
    if (st != MIYURA_OK && r.not_ok++ == 0 && std::getenv("MYR_FROZEN_REF_TRACE"))
        std::fprintf(stderr, "first non-OK status %d at call %u\n", static_cast<int>(st), r.calls);
}

bool g_emit_snapshots = false;
const int kSnapCall = 80;

std::string snap_path(const char* name) {
    return std::string(MIYURA_TEST_DATA_DIR) + "/frozen_v1_ref/" + name + "_c80.bin";
}

std::string run_scenario(const Spec& s, Run* out_run) {
    Run& r = *out_run;
    Scene sc(s);
    MiyuraInstance* a = nullptr;
    MiyuraInstance* b = nullptr;
    MiyuraStatus st = miyura_create(&sc.cfg, &a);
    hash_status(r, st);
    if (st != MIYURA_OK) return "create failed";
    const uint32_t nodes = total_nodes(sc.m), terms = total_terminals(sc.m);
    std::string err;
    for (int i = 1; i <= s.frames; ++i) {
        const bool adv = s.policy == MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
        Frame f = frame_at(sc, i, adv ? 1.0f : manual_dt(i));
        auto call = [&](MiyuraInstance* inst, Output& o, uint32_t* subs) {
            o.fill(0xAB);
            if (i == 1 && !adv) {
                MiyuraWarmupInput w{};
                fill_from_frame(&w, f);
                std::vector<MiyuraChainFrameControl> wctl(f.ctl);
                for (auto& c : wctl) {
                    c.reset_mode = 0;
                    c.reset_pose_count = 0;
                    c.reset_poses = nullptr;
                }
                w.chains = wctl.data();
                MiyuraStatus ws = miyura_warmup(inst, &w, 3, &o.out);
                if (ws != MIYURA_OK) return ws;
            }
            if (adv) {
                MiyuraTimeAdvanceInput t{};
                fill_from_frame(&t, f);
                t.pause = (i >= 130 && i < 135) ? 1 : 0;
                t.force_teleport_reset = (i == 150) ? 1 : 0;
                t.skip = (i == 155) ? 1 : 0;
                return miyura_advance_time(inst, advance_delta(i), &t, &o.out, subs);
            }
            return miyura_step(inst, &f.in, &o.out);
        };
        Output oa(nodes, terms);
        uint32_t sa = 0xDEADBEEFu;
        MiyuraStatus ra = call(a, oa, &sa);
        hash_status(r, ra);
        r.h.u32(sa);
        const std::vector<uint8_t> ba = oa.bytes();
        r.h.update(ba.data(), ba.size());
        ++r.calls;
        if (b) {
            Output ob(nodes, terms);
            uint32_t sb = 0xDEADBEEFu;
            MiyuraStatus rb = call(b, ob, &sb);
            if (rb != ra || sb != sa || ob.bytes() != ba) {
                r.resumed_ok = false;
                if (err.empty()) err = "resumed instance diverged at call " + std::to_string(i);
            }
        }
        if (i % 40 == 0) {
            uint32_t sz = 0;
            hash_status(r, miyura_query_state_size(a, &sz));
            std::vector<uint8_t> blob(sz);
            hash_status(r, miyura_save_state(a, blob.data(), sz));
            r.h.u32(sz);
            r.h.update(blob.data(), blob.size());
            ++r.snapshots;
            if (!b) hash_status(r, miyura_create(&sc.cfg, &b));
            std::vector<uint8_t> src = blob;
            if (i == kSnapCall && g_emit_snapshots) {
                std::ofstream o(snap_path(s.name), std::ios::binary);
                o.write(reinterpret_cast<const char*>(blob.data()), static_cast<std::streamsize>(blob.size()));
                if (!o && err.empty()) err = "cannot write " + snap_path(s.name);
            } else if (i == kSnapCall) {
                std::ifstream in(snap_path(s.name), std::ios::binary);
                std::vector<uint8_t> file((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
                if (file != blob) {
                    r.resumed_ok = false;
                    if (err.empty()) err = "call-80 snapshot differs from the d25ace0 file " + snap_path(s.name);
                } else {
                    src = file;
                }
            }
            if (b) {
                MiyuraStatus ls = miyura_load_state(b, src.data(), sz);
                hash_status(r, ls);
                std::vector<uint8_t> again(sz);
                if (ls != MIYURA_OK || miyura_save_state(b, again.data(), sz) != MIYURA_OK || again != blob) {
                    r.resumed_ok = false;
                    if (err.empty()) err = "snapshot round trip failed at call " + std::to_string(i);
                }
            }
        }
    }
    if (b) miyura_destroy(b);
    miyura_destroy(a);
    return err;
}

std::string hex(const uint8_t d[32]) {
    static const char* hx = "0123456789abcdef";
    std::string s;
    for (int i = 0; i < 32; ++i) {
        s.push_back(hx[d[i] >> 4]);
        s.push_back(hx[d[i] & 15]);
    }
    return s;
}

std::string manifest_line(const Spec& s, std::string* err) {
    Run r;
    *err = run_scenario(s, &r);
    uint8_t d[32];
    r.h.finish(d);
    return std::string(s.name) + " " + std::to_string(r.calls) + " " + std::to_string(r.snapshots) + " " + std::to_string(r.not_ok) + " " +
           hex(d);
}

std::string manifest_path() { return std::string(MIYURA_TEST_DATA_DIR) + "/frozen_v1_ref/manifest.txt"; }

std::string expected_line(const char* name) {
    std::ifstream in(manifest_path());
    std::string line;
    const std::string key = std::string(name) + " ";
    while (std::getline(in, line))
        if (line.compare(0, key.size(), key) == 0) return line;
    return "";
}

void check_spec(const Spec& s) {
    std::string err;
    const std::string got = manifest_line(s, &err);
    if (!err.empty()) tfw::report_fail(__FILE__, __LINE__, std::string(s.name) + ": " + err);
    const std::string want = expected_line(s.name);
    if (want.empty()) tfw::report_fail(__FILE__, __LINE__, std::string("no reference line for ") + s.name + " in " + manifest_path());
    CHECK(got == want);
    if (got != want) std::printf("  %s\n  got  %s\n  want %s\n", s.name, got.c_str(), want.c_str());
}

}

TEST(frozen_ref_p2_manual_ref) { check_spec(kSpecs[0]); }
TEST(frozen_ref_p2_substep_ref) { check_spec(kSpecs[1]); }
TEST(frozen_ref_p2_manual_fast) { check_spec(kSpecs[2]); }
TEST(frozen_ref_p1_manual_ref) { check_spec(kSpecs[3]); }
TEST(frozen_ref_p1_manual_fast) { check_spec(kSpecs[4]); }

int main(int argc, char** argv) {
    if (argc > 1 && (std::strcmp(argv[1], "--emit") == 0 || std::strcmp(argv[1], "--emit-snapshots") == 0)) {
        g_emit_snapshots = std::strcmp(argv[1], "--emit-snapshots") == 0;
        int bad = 0;
        for (const Spec& s : kSpecs) {
            std::string err;
            std::printf("%s\n", manifest_line(s, &err).c_str());
            if (!err.empty()) {
                std::fprintf(stderr, "%s: %s\n", s.name, err.c_str());
                bad = 1;
            }
        }
        return bad;
    }
    return tfw::run_all(argc, argv);
}
