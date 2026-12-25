// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstring>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "r4_alloc.h"
#include "rig_human_synth.h"
#include "tfw.h"

namespace {

struct Sess {
    MiyuraRigSession* s = nullptr;
    ~Sess() {
        if (s) miyura_rig_session_destroy(s);
    }
};

std::string with_ext(const std::string& doc, const std::string& preset, const std::string& ext) {
    const std::string tag = std::string("\"name\": \"") + preset + "\",";
    std::string s = doc;
    const size_t at = s.find(tag);
    CHECK(at != std::string::npos);
    if (at != std::string::npos) s.insert(at + tag.size(), "\"extensions\": " + ext + ",");
    return s;
}
MiyuraRigStatus load(hs::Harness& h, const std::string& doc) {
    return miyura_rig_load_presets(h.ctx, doc.data(), doc.size(), &h.err);
}
MiyuraRigStatus rebuild(hs::Harness& h) {
    MiyuraRigBuildOptions bo{};
    bo.struct_size = sizeof bo;
    return miyura_rig_build_model(h.ctx, &bo, &h.err);
}
MiyuraRigChainBuildInfo build_info(hs::Harness& h, uint32_t chain) {
    MiyuraRigChainBuildInfo bi{};
    bi.struct_size = sizeof bi;
    CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, chain, &bi), MIYURA_RIG_OK);
    return bi;
}
uint32_t chain_count(hs::Harness& h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_rig_get_chain_count(h.ctx, &n), MIYURA_RIG_OK);
    return n;
}
// First discovered chain built as a core chain, and its effective preset name.
uint32_t first_core_chain(hs::Harness& h, std::string& preset) {
    const uint32_t n = chain_count(h);
    for (uint32_t c = 0; c < n; ++c) {
        const MiyuraRigChainBuildInfo bi = build_info(h, c);
        if (bi.core_chain_index < 0) continue;
        char buf[256] = {};
        size_t need = 0;
        CHECK_EQ(miyura_rig_get_preset_name(h.ctx, static_cast<uint32_t>(bi.effective_preset), buf, sizeof buf, &need), MIYURA_RIG_OK);
        preset = buf;
        return c;
    }
    CHECK(false);
    return 0u;
}
std::vector<int32_t> suggested(hs::Harness& h) {
    size_t need = 0;
    CHECK_EQ(miyura_rig_suggest_chain_reference_bones(h.ctx, nullptr, 0, &need), MIYURA_RIG_ERR_BUFFER_TOO_SMALL);
    std::vector<int32_t> v(need, -2);
    CHECK_EQ(miyura_rig_suggest_chain_reference_bones(h.ctx, v.data(), v.size(), &need), MIYURA_RIG_OK);
    return v;
}
std::vector<int32_t> reference(hs::Harness& h) {
    size_t need = 0;
    std::vector<int32_t> v(chain_count(h), -2);
    CHECK_EQ(miyura_rig_get_chain_reference_bones(h.ctx, v.data(), v.size(), &need), MIYURA_RIG_OK);
    CHECK_EQ(need, v.size());
    return v;
}
uint32_t root_slots(hs::Harness& h) {
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    CHECK_EQ(miyura_rig_query_model_counts(h.ctx, &mc), MIYURA_RIG_OK);
    return mc.root_slot_count;
}
MiyuraRigSession* from_build(hs::Harness& h) {
    MiyuraRigSession* s = nullptr;
    CHECK_EQ(miyura_rig_session_create_from_build(h.ctx, nullptr, nullptr, &s, &h.err), MIYURA_RIG_OK);
    return s;
}
uint32_t out_rows(MiyuraRigSession* s) {
    MiyuraRigSessionInfo si{};
    si.struct_size = sizeof si;
    CHECK_EQ(miyura_rig_session_query_info(s, &si), MIYURA_RIG_OK);
    return si.output_bone_count;
}
MiyuraRigStatus step(hs::Harness& h, MiyuraRigSession* s, const std::vector<float>& in, uint64_t f, uint32_t flags,
                     std::vector<float>& q) {
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);
    so.flags = flags;
    so.frame_index = f;
    q.resize(static_cast<size_t>(out_rows(s)) * 4u);
    return miyura_rig_session_step_online(s, in.data(), nullptr, &so, q.data(), nullptr, &h.err);
}
std::vector<uint8_t> snap(MiyuraRigSession* s) {
    size_t n = 0, w = 0;
    CHECK_EQ(miyura_rig_session_snapshot_size(s, &n), MIYURA_RIG_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_rig_session_snapshot_save(s, b.data(), n, &w), MIYURA_RIG_OK);
    return b;
}

}  // namespace

TEST(r43_reference_bones_set_get_suggest) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const uint32_t n = chain_count(h);
    CHECK(n > 0u);
    const std::vector<int32_t> sg = suggested(h);
    CHECK_EQ(sg.size(), static_cast<size_t>(n));
    const int32_t nb = static_cast<int32_t>(h.human.rig.names.size());
    uint32_t some = 0;
    for (int32_t b : sg) {
        CHECK(b >= -1 && b < nb);
        some += b >= 0 ? 1u : 0u;
    }
    CHECK(some > 0u);  // a recognized humanoid gets suggestions
    for (int32_t b : reference(h)) CHECK_EQ(b, -1);  // nothing set
    // argument checks
    std::vector<int32_t> v(n, -1);
    CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, v.data(), n + 1u, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    v[0] = nb;
    CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, v.data(), n, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(h.err.code, static_cast<uint32_t>(MIYURA_RIG_CODE_BAD_BONE_INDEX));
    CHECK_EQ(h.err.chain_index, 0);
    v[0] = -2;
    CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, v.data(), n, &h.err), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, nullptr, 1u, &h.err), MIYURA_RIG_ERR_NULL_POINTER);
    // round trip, kept across rediscovery by root name, cleared by NULL / 0
    v = sg;
    CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, v.data(), n, &h.err), MIYURA_RIG_OK);
    CHECK(reference(h) == sg);
    CHECK_EQ(miyura_rig_discover_chains(h.ctx, 0u, &h.err), MIYURA_RIG_OK);
    CHECK(reference(h) == sg);
    CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, nullptr, 0u, &h.err), MIYURA_RIG_OK);
    for (int32_t b : reference(h)) CHECK_EQ(b, -1);
}

TEST(r43_reference_bones_build) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    const std::string base = h.presets_json;
    std::string tw;
    const uint32_t c0 = first_core_chain(h, tw);
    const uint32_t slots0 = root_slots(h);
    const std::vector<int32_t> sg = suggested(h);
    // a reference with blend_weight 0 is refused by the core and mapped to the preset's blend_weight
    std::vector<int32_t> v(sg.size(), -1);
    v[c0] = sg[c0] >= 0 ? sg[c0] : 0;
    CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, v.data(), static_cast<uint32_t>(v.size()), &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_ERR_SCHEMA);
    CHECK(std::string(h.err.path).find("/extensions/x5/blend_weight") != std::string::npos);
    // with a blend weight it builds; the reference bone joins the root slot table only when it is new there
    CHECK_EQ(load(h, with_ext(base, tw, R"({"x5": {"blend_weight": 0.5}})")), MIYURA_RIG_OK);
    CHECK(root_slots(h) >= slots0);
    {
        // the chain build info reads the reference in effect back
        MiyuraRigChainBuildInfo bi{};
        bi.struct_size = sizeof bi;
        CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, c0, &bi), MIYURA_RIG_OK);
        CHECK_EQ(bi.x5_reference_bone, v[c0]);
    }
    {
        Sess s;
        s.s = from_build(h);
        std::vector<float> q;
        const std::vector<float> pose = h.human.rig.pose();
        CHECK_EQ(step(h, s.s, pose, 0u, MIYURA_RIG_STEP_FLAG_RESET_STATE, q), MIYURA_RIG_OK);
        CHECK_EQ(step(h, s.s, pose, 1u, 0u, q), MIYURA_RIG_OK);
    }
    // without an explicit bone the suggestion is used (blend_weight > 0); X5 off adds no slot
    CHECK_EQ(miyura_rig_set_chain_reference_bones(h.ctx, nullptr, 0u, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), sg[c0] >= 0 ? MIYURA_RIG_OK : MIYURA_RIG_ERR_SCHEMA);
    CHECK_EQ(miyura_rig_set_extension_mode(h.ctx, 5u, MIYURA_RIG_EXT_MODE_OFF, &h.err), MIYURA_RIG_OK);
    CHECK_EQ(rebuild(h), MIYURA_RIG_OK);
    CHECK_EQ(root_slots(h), slots0);
    {
        MiyuraRigChainBuildInfo bi{};
        bi.struct_size = sizeof bi;
        CHECK_EQ(miyura_rig_get_chain_build_info(h.ctx, c0, &bi), MIYURA_RIG_OK);
        CHECK_EQ(bi.x5_reference_bone, -1);  // X5 off: no reference
    }
}

TEST(r43_extension_stats_by_chain) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    std::string tw;
    const uint32_t c0 = first_core_chain(h, tw);
    CHECK_EQ(load(h, with_ext(h.presets_json, tw,
                              R"({"x5": {"translation_ratio": 0.5, "jump_policy": 1, "jump_translation_threshold": 0.4}})")),
             MIYURA_RIG_OK);
    Sess s;
    s.s = from_build(h);
    MiyuraRigX5Stats s5{};
    MiyuraRigX9Stats s9{};
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 9u, -1, &s9, sizeof s9), MIYURA_RIG_ERR_UNSUPPORTED_EXTENSION);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, -1, &s5, 12u), MIYURA_RIG_ERR_INVALID_STRUCT_SIZE);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, -2, &s5, sizeof s5), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, 100000, &s5, sizeof s5), MIYURA_RIG_ERR_NOT_FOUND);
    CHECK_EQ(miyura_rig_session_read_extension_stats(nullptr, 5u, -1, &s5, sizeof s5), MIYURA_RIG_ERR_NULL_POINTER);
    // a discovered chain merged into a sheet has no core chain
    const uint32_t n = chain_count(h);
    for (uint32_t c = 0; c < n; ++c)
        if (build_info(h, c).core_chain_index < 0)
            CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, static_cast<int32_t>(c), &s5, sizeof s5),
                     MIYURA_RIG_ERR_NOT_FOUND);
    std::vector<float> q;
    std::vector<float> pose = h.human.rig.pose();
    CHECK_EQ(step(h, s.s, pose, 0u, MIYURA_RIG_STEP_FLAG_RESET_STATE, q), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, static_cast<int32_t>(c0), &s5, sizeof s5), MIYURA_RIG_OK);
    CHECK_EQ(s5.jump_count, 0u);
    // a 2 m teleport of the whole body fires the reset policy on the chain
    for (size_t b = 0; b < h.human.rig.names.size(); ++b) pose[b * 16 + 3] += 2.0f;
    CHECK_EQ(step(h, s.s, pose, 1u, 0u, q), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, static_cast<int32_t>(c0), &s5, sizeof s5), MIYURA_RIG_OK);
    CHECK(s5.fired_policy == 1u && s5.jump_count == 1u && s5.flags == 0u);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, -1, &s5, sizeof s5), MIYURA_RIG_OK);
    CHECK(s5.jump_count >= 1u);
    CHECK_EQ(step(h, s.s, pose, 2u, 0u, q), MIYURA_RIG_OK);
    CHECK_EQ(miyura_rig_session_read_extension_stats(s.s, 5u, static_cast<int32_t>(c0), &s5, sizeof s5), MIYURA_RIG_OK);
    CHECK(s5.fired_policy == 0u && s5.jump_count == 1u);
}

TEST(r43_diag_residuals_flag) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    Sess s;
    s.s = from_build(h);
    std::vector<float> q;
    const std::vector<float> pose = h.human.rig.pose();
    CHECK_EQ(MIYURA_RIG_STEP_FLAGS_KNOWN, 0x1Fu);
    CHECK_EQ(step(h, s.s, pose, 0u, MIYURA_RIG_STEP_FLAG_RESET_STATE, q), MIYURA_RIG_OK);
    CHECK_EQ(step(h, s.s, pose, 1u, 1u << 5, q), MIYURA_RIG_ERR_INVALID_ARGUMENT);
    // residual diagnostics change no output bit
    Sess t;
    t.s = from_build(h);
    std::vector<float> qa, qb;
    std::vector<float> in = pose;
    CHECK_EQ(step(h, t.s, in, 0u, MIYURA_RIG_STEP_FLAG_RESET_STATE, qb), MIYURA_RIG_OK);
    for (uint64_t f = 1; f < 8u; ++f) {
        for (size_t b = 0; b < h.human.rig.names.size(); ++b) in[b * 16 + 3] += 0.05f;
        CHECK_EQ(step(h, s.s, in, f, MIYURA_RIG_STEP_FLAG_DIAG_RESIDUALS, qa), MIYURA_RIG_OK);
        CHECK_EQ(step(h, t.s, in, f, 0u, qb), MIYURA_RIG_OK);
        CHECK(std::memcmp(qa.data(), qb.data(), qa.size() * sizeof(float)) == 0);
    }
    MiyuraFrameStats fs{};
    CHECK_EQ(miyura_rig_session_read_core_stats(s.s, MIYURA_BODY_KIND_CHAIN, -1, &fs, sizeof fs, &h.err), MIYURA_RIG_OK);
}

TEST(r43_immediate_warmup) {
    hs::Harness h;
    CHECK(h.build(hs::make_human()));
    Sess s;
    s.s = from_build(h);
    std::vector<float> q;
    std::vector<float> pose = h.human.rig.pose();
    CHECK_EQ(miyura_rig_session_warmup(nullptr, pose.data(), nullptr, 1u, &h.err), MIYURA_RIG_ERR_NULL_POINTER);
    CHECK_EQ(miyura_rig_session_warmup(s.s, nullptr, nullptr, 1u, &h.err), MIYURA_RIG_ERR_NULL_POINTER);
    CHECK_EQ(miyura_rig_session_warmup(s.s, pose.data(), nullptr, MIYURA_MAX_WARMUP_STEPS + 1u, &h.err),
             MIYURA_RIG_ERR_LIMIT_EXCEEDED);
    CHECK_EQ(step(h, s.s, pose, 0u, MIYURA_RIG_STEP_FLAG_RESET_STATE, q), MIYURA_RIG_OK);
    // a bad pose fails and leaves the session as it was
    const std::vector<uint8_t> before = snap(s.s);
    std::vector<float> bad = pose;
    bad[3] = std::nanf("");
    CHECK(miyura_rig_session_warmup(s.s, bad.data(), nullptr, 4u, &h.err) != MIYURA_RIG_OK);
    CHECK(snap(s.s) == before);
    // a good one: no heap allocation, the state moves (a raised pose settles), no frame advance
    for (size_t b = 0; b < h.human.rig.names.size(); ++b) pose[b * 16 + 7] += 0.3f;
    {
        AllocScope a;
        CHECK_EQ(miyura_rig_session_warmup(s.s, pose.data(), nullptr, 30u, &h.err), MIYURA_RIG_OK);
        CHECK_EQ(a.count(), 0u);
    }
    CHECK(snap(s.s) != before);
    CHECK_EQ(step(h, s.s, pose, 1u, 0u, q), MIYURA_RIG_OK);
}

TFW_MAIN()
