// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "miyura/miyura_v1.h"
#include "test_util.h"
#include "tfw.h"
#include "v1_fixture.h"

using namespace tu2;

namespace {

constexpr uint32_t kNoField = MIYURA_ERROR_NO_FIELD;
#define OFF(T, f) static_cast<uint32_t>(offsetof(T, f))

struct Hanging {
    ModelBuilder mb;
    Hanging() { mb.add_hanging_chain(5, 0.05f); }
};

MiyuraCreateInfo info3(const MiyuraModelDesc* model, uint32_t run_mode = MIYURA_RUN_MODE_REFERENCE) {
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = run_mode;
    ci.model = model;
    return ci;
}

MiyuraCreateInfo info_frozen(uint32_t profile, uint32_t run_mode, const MiyuraV1InstanceConfig* cfg) {
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = profile;
    ci.run_mode = run_mode;
    ci.legacy_config = cfg;
    ci.legacy_config_size = sizeof(MiyuraV1InstanceConfig);
    return ci;
}

MiyuraErrorInfo fresh_err() {
    MiyuraErrorInfo e;
    std::memset(&e, 0xCD, sizeof e);
    e.struct_size = sizeof e;
    return e;
}

// One create_ex call that must fail with exactly this detail; *out_inst must come back NULL.
void expect_fail(int line, const MiyuraCreateInfo* ci, MiyuraStatus st, uint32_t stage, uint32_t field,
                 int32_t obj = -1, int32_t sub = -1) {
    MiyuraInstance* inst = reinterpret_cast<MiyuraInstance*>(static_cast<uintptr_t>(0x1234));
    MiyuraErrorInfo e = fresh_err();
    const MiyuraStatus got = miyura_create_ex(ci, &inst, &e);
    if (got != st || e.status != st || e.stage != stage || e.field_offset != field || e.object_index != obj ||
        e.sub_index != sub || inst != nullptr) {
        tfw::report_fail(__FILE__, line,
                         "create_ex detail: got status " + std::to_string(got) + "/" + std::to_string(e.status) +
                             " stage " + std::to_string(e.stage) + " field " + std::to_string(e.field_offset) +
                             " obj " + std::to_string(e.object_index) + " sub " + std::to_string(e.sub_index) +
                             "; want " + std::to_string(st) + " stage " + std::to_string(stage) + " field " +
                             std::to_string(field) + " obj " + std::to_string(obj) + " sub " + std::to_string(sub));
    }
    if (st != MIYURA_ERR_LEGACY_BACKEND_REJECTED) CHECK_EQ(e.legacy_status, 0);
    CHECK_EQ(e.flags, 0u);
    CHECK_EQ(e.reserved0[0], 0u);
    CHECK_EQ(e.reserved0[1], 0u);
    if (inst) miyura_destroy(inst);
}
#define EXPECT_FAIL(...) expect_fail(__LINE__, __VA_ARGS__)

std::vector<uint8_t> run_native(MiyuraInstance* inst, uint32_t nodes, uint32_t frames) {
    std::vector<uint8_t> out;
    FrameBuilder fb(1, 0);
    OutputBuffer ob(nodes);
    for (uint32_t k = 0; k < frames; ++k) {
        fb.roots[0] = mat_rot_y(0.03 * k, 0.02f * static_cast<float>(k), 0.0f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        tfw::append_bytes(out, ob.chain_mats.data(), ob.chain_mats.size());
    }
    return out;
}

MiyuraInstanceIdentity identity_of(const MiyuraInstance* inst) {
    MiyuraInstanceIdentity id;
    std::memset(&id, 0xCD, sizeof id);
    id.struct_size = sizeof id;
    CHECK_EQ(miyura_query_identity(inst, &id), MIYURA_OK);
    return id;
}

}  // namespace

// ------------------------------------------------------------------------------------------- steps 1 to 3
TEST(a21_11_step1_null_arguments) {
    Hanging h;
    MiyuraCreateInfo ci = info3(&h.mb.desc);
    MiyuraErrorInfo e = fresh_err();
    CHECK_EQ(miyura_create_ex(&ci, nullptr, &e), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(e.stage, MIYURA_STAGE_ARGUMENT);
    CHECK_EQ(e.field_offset, kNoField);
    EXPECT_FAIL(nullptr, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT, kNoField);
    // err may be NULL
    MiyuraInstance* inst = reinterpret_cast<MiyuraInstance*>(static_cast<uintptr_t>(0x1234));
    CHECK_EQ(miyura_create_ex(nullptr, &inst, nullptr), MIYURA_ERR_INVALID_ARG);
    CHECK(inst == nullptr);
}

TEST(a21_11_step2_struct_size) {
    Hanging h;
    for (uint32_t sz : {0u, 63u, 65u, 128u}) {
        MiyuraCreateInfo ci = info3(&h.mb.desc);
        ci.struct_size = sz;
        ci.flags = 1u;  // a later step's violation is not reported
        EXPECT_FAIL(&ci, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE, OFF(MiyuraCreateInfo, struct_size));
    }
}

TEST(a21_11_step3_flags_reserved_extensions_pointer) {
    Hanging h;
    MiyuraCreateInfo ci = info3(&h.mb.desc);
    ci.flags = 0x80000000u;
    ci.profile_version = 9u;  // step 4 violation too: step 3 wins
    EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, flags));
    // reserved0[1..2] became ext_params (checked in step 6, see myr_test_r2_ext)
    ci = info3(&h.mb.desc);
    ci.reserved0 = 1u;
    EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, reserved0));
    MiyuraExtensionSelect sel{1u, 1u};
    ci = info3(&h.mb.desc);
    ci.extensions = &sel;  // extension_count == 0
    EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, extensions));
    // applies to every profile
    ci = info_frozen(MIYURA_PROFILE_VERSION_1, 0u, v1_fixture_config(1u, 0u));
    ci.extensions = &sel;
    EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, extensions));
}

// ------------------------------------------------------------------------------------------- steps 4 and 5
TEST(a21_11_step4_step5_profile_and_run_mode) {
    Hanging h;
    for (uint32_t pv : {0u, 4u, 0xFFFFFFFFu}) {
        MiyuraCreateInfo ci = info3(&h.mb.desc);
        ci.profile_version = pv;
        ci.run_mode = 7u;  // step 5 violation too
        EXPECT_FAIL(&ci, MIYURA_ERR_UNSUPPORTED_PROFILE, MIYURA_STAGE_IDENTITY, OFF(MiyuraCreateInfo, profile_version));
    }
    for (uint32_t pv : {1u, 2u, 3u}) {
        for (uint32_t rm : {2u, 0x80000000u}) {
            MiyuraCreateInfo ci = info3(nullptr);  // step 6 violation too
            ci.profile_version = pv;
            ci.run_mode = rm;
            EXPECT_FAIL(&ci, MIYURA_ERR_UNSUPPORTED_PROFILE, MIYURA_STAGE_IDENTITY, OFF(MiyuraCreateInfo, run_mode));
        }
    }
}

// ------------------------------------------------------------------------------------------- step 6, profile 3
TEST(a21_11_step6_profile3_fields_in_order) {
    Hanging h;
    MiyuraExtensionSelect sel{1u, 1u};
    MiyuraCreateInfo ci = info3(nullptr);
    ci.legacy_config = &h;  // later violations in the same step
    EXPECT_FAIL(&ci, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, model));
    ci = info3(&h.mb.desc);
    ci.legacy_config = &h;
    ci.legacy_config_size = 4u;
    EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, legacy_config));
    ci = info3(&h.mb.desc);
    ci.legacy_config_size = 72u;
    ci.extension_count = 1u;
    ci.extensions = &sel;
    EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, legacy_config_size));
    // extension selection precedes the model's struct size and version
    MiyuraModelDesc bad = h.mb.desc;
    bad.struct_size = 8u;
    ci = info3(&bad);
    ci.extension_count = 1u;
    ci.extensions = &sel;
    EXPECT_FAIL(&ci, MIYURA_ERR_UNSUPPORTED_EXTENSION, MIYURA_STAGE_EXTENSION, kNoField, 0);
    ci = info3(&bad);
    EXPECT_FAIL(&ci, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE, OFF(MiyuraModelDesc, struct_size));
    bad = h.mb.desc;
    bad.abi_major = 1u;
    ci = info3(&bad);
    EXPECT_FAIL(&ci, MIYURA_ERR_UNSUPPORTED_VERSION, MIYURA_STAGE_VERSION, OFF(MiyuraModelDesc, abi_major));
    bad = h.mb.desc;
    bad.abi_minor = 2u;
    ci = info3(&bad);
    EXPECT_FAIL(&ci, MIYURA_ERR_UNSUPPORTED_VERSION, MIYURA_STAGE_VERSION, OFF(MiyuraModelDesc, abi_minor));
}

// -------------------------------------------------------------------------------------------
TEST(a21_14_extension_rules_report_first_offender) {
    Hanging h;
    MiyuraCreateInfo ci = info3(&h.mb.desc);
    ci.extension_count = 2u;
    EXPECT_FAIL(&ci, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_EXTENSION, OFF(MiyuraCreateInfo, extensions));
    // rules 1 to 6 each make the selection fail; the index is the first offending entry
    const uint32_t bad_ids[] = {0u, 0xFFFFFFFFu, 0x1000u, 0x7FFFu, 0x8000u, 0x7FFFFFFFu, 1u, 0x0FFFu};
    for (uint32_t id : bad_ids) {
        MiyuraExtensionSelect sel[1] = {{id, 1u}};
        ci = info3(&h.mb.desc);
        ci.extension_count = 1u;
        ci.extensions = sel;
        EXPECT_FAIL(&ci, MIYURA_ERR_UNSUPPORTED_EXTENSION, MIYURA_STAGE_EXTENSION, kNoField, 0);
    }
    // ordering and duplicates, first offender is entry 0 in because nothing is registered
    MiyuraExtensionSelect two[2] = {{5u, 1u}, {5u, 1u}};
    ci = info3(&h.mb.desc);
    ci.extension_count = 2u;
    ci.extensions = two;
    EXPECT_FAIL(&ci, MIYURA_ERR_UNSUPPORTED_EXTENSION, MIYURA_STAGE_EXTENSION, kNoField, 0);
    // FAST is subject to the same rules
    ci.run_mode = MIYURA_RUN_MODE_FAST;
    EXPECT_FAIL(&ci, MIYURA_ERR_UNSUPPORTED_EXTENSION, MIYURA_STAGE_EXTENSION, kNoField, 0);
}

// ------------------------------------------------------------------------------------------- step 6, profiles 1 and 2
TEST(a21_11_step6_profiles_1_2_fields_in_order) {
    Hanging h;
    MiyuraExtensionSelect sel{1u, 1u};
    for (uint32_t pv : {1u, 2u}) {
        const MiyuraV1InstanceConfig* cfg = v1_fixture_config(pv, 0u);
        MiyuraCreateInfo ci = info_frozen(pv, 0u, nullptr);
        ci.model = &h.mb.desc;
        EXPECT_FAIL(&ci, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, legacy_config));
        ci = info_frozen(pv, 0u, cfg);
        ci.model = &h.mb.desc;
        ci.extension_count = 1u;
        EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, model));
        ci = info_frozen(pv, 0u, cfg);
        ci.extension_count = 1u;
        ci.extensions = &sel;
        EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, extension_count));
        for (uint64_t sz : {uint64_t{0}, uint64_t{sizeof(MiyuraV1InstanceConfig) - 1u}, uint64_t{sizeof(MiyuraV1InstanceConfig) + 8u}}) {
            ci = info_frozen(pv, 0u, cfg);
            ci.legacy_config_size = sz;
            EXPECT_FAIL(&ci, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE, OFF(MiyuraCreateInfo, legacy_config_size));
        }
    }
}

// ------------------------------------------------------------------------------------------- step 8
TEST(a21_11_step8_profile3_model_validation_continues_after_version) {
    Hanging h;
    MiyuraModelDesc bad = h.mb.desc;
    bad.flags = 4u;
    MiyuraCreateInfo ci = info3(&bad);
    EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_MODEL, OFF(MiyuraModelDesc, flags));
    // the 2.0 entry point keeps its return code for the same input
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&bad, &inst), MIYURA_ERR_VALIDATION_FAILED);
    CHECK(inst == nullptr);
    // a chain fault carries the chain index
    ModelBuilder two;
    two.add_hanging_chain(4, 0.05f);
    two.add_hanging_chain(4, 0.05f);
    two.finalize();
    two.chains[1].node_count = 0u;  // after finalize, which recounts the nodes
    ci = info3(&two.desc);
    MiyuraErrorInfo e = fresh_err();
    const MiyuraStatus st = miyura_create_ex(&ci, &inst, &e);
    CHECK(st != MIYURA_OK);
    CHECK_EQ(e.stage, MIYURA_STAGE_CHAIN);
    CHECK_EQ(e.object_index, 1);
    CHECK_EQ(miyura_create(&two.desc, &inst), st);
}

TEST(a21_11_step8_frozen_identity_must_match_config) {
    // profile and run mode written in the frozen configuration must equal the info fields
    const MiyuraV1InstanceConfig* p1 = v1_fixture_config(1u, 0u);
    MiyuraCreateInfo ci = info_frozen(MIYURA_PROFILE_VERSION_2, 0u, p1);
    EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_LEGACY_BACKEND, kNoField);
    ci = info_frozen(MIYURA_PROFILE_VERSION_1, MIYURA_RUN_MODE_FAST, p1);
    EXPECT_FAIL(&ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_LEGACY_BACKEND, kNoField);
}

TEST(a21_11_step8_backend_rejection_carries_the_1x_status) {
    // a frozen configuration the backend refuses: create_ex reports LEGACY_BACKEND_REJECTED with the very status
    // miyura_v1_create returns for it
    MiyuraV1InstanceConfig cfg = *v1_fixture_config(2u, 0u);
    MiyuraV1ModelDesc model = *cfg.model;
    model.chain_count = 0u;
    cfg.model = &model;
    MiyuraInstance* v1 = nullptr;
    const MiyuraV1Status want = miyura_v1_create(&cfg, &v1);
    CHECK(want != MIYURA_V1_OK);
    CHECK(v1 == nullptr);
    MiyuraCreateInfo ci = info_frozen(2u, 0u, &cfg);
    MiyuraInstance* inst = nullptr;
    MiyuraErrorInfo e = fresh_err();
    CHECK_EQ(miyura_create_ex(&ci, &inst, &e), MIYURA_ERR_LEGACY_BACKEND_REJECTED);
    CHECK(inst == nullptr);
    CHECK_EQ(e.stage, MIYURA_STAGE_LEGACY_BACKEND);
    CHECK_EQ(e.legacy_status, static_cast<int32_t>(want));
    CHECK_EQ(e.field_offset, kNoField);
    // backend's own struct-size rule
    cfg = *v1_fixture_config(1u, 0u);
    cfg.struct_size = 8u;
    const MiyuraV1Status want2 = miyura_v1_create(&cfg, &v1);
    ci = info_frozen(1u, 0u, &cfg);
    e = fresh_err();
    CHECK_EQ(miyura_create_ex(&ci, &inst, &e), MIYURA_ERR_LEGACY_BACKEND_REJECTED);
    CHECK_EQ(e.legacy_status, static_cast<int32_t>(want2));
}

// -------------------------------------------------------------------------------------------
TEST(a21_33_error_info_write_rules) {
    Hanging h;
    MiyuraCreateInfo ci = info3(&h.mb.desc);
    ci.flags = 1u;
    MiyuraInstance* inst = nullptr;
    // wrong struct_size: the call runs, err is untouched
    for (uint32_t sz : {0u, 47u, 49u, 64u}) {
        MiyuraErrorInfo e;
        std::memset(&e, 0xCD, sizeof e);
        e.struct_size = sz;
        CHECK_EQ(miyura_create_ex(&ci, &inst, &e), MIYURA_ERR_VALIDATION_FAILED);
        const uint8_t* b = reinterpret_cast<const uint8_t*>(&e);
        bool untouched = true;
        for (size_t i = 4; i < sizeof e; ++i) untouched = untouched && b[i] == 0xCD;
        CHECK(untouched);
    }
    // success: err is untouched
    ci.flags = 0u;
    MiyuraErrorInfo e;
    std::memset(&e, 0xCD, sizeof e);
    e.struct_size = sizeof e;
    CHECK_EQ(miyura_create_ex(&ci, &inst, &e), MIYURA_OK);
    CHECK(inst != nullptr);
    const uint8_t* b = reinterpret_cast<const uint8_t*>(&e);
    bool untouched = true;
    for (size_t i = 4; i < sizeof e; ++i) untouched = untouched && b[i] == 0xCD;
    CHECK(untouched);
    miyura_destroy(inst);
}

// -------------------------------------------------------------------------------------------
TEST(a21_12_fast_identity_and_outputs_equal_reference) {
    Hanging h;
    MiyuraInstance* ref = nullptr;
    MiyuraInstance* fast = nullptr;
    MiyuraInstance* legacy = nullptr;
    MiyuraCreateInfo ci = info3(&h.mb.desc, MIYURA_RUN_MODE_REFERENCE);
    CHECK_EQ(miyura_create_ex(&ci, &ref, nullptr), MIYURA_OK);
    ci.run_mode = MIYURA_RUN_MODE_FAST;
    CHECK_EQ(miyura_create_ex(&ci, &fast, nullptr), MIYURA_OK);
    CHECK_EQ(miyura_create(&h.mb.desc, &legacy), MIYURA_OK);
    if (!ref || !fast || !legacy) return;
    const MiyuraInstanceIdentity ir = identity_of(ref), ifa = identity_of(fast), il = identity_of(legacy);
    CHECK_EQ(ir.profile_version, 3u);
    CHECK_EQ(ir.run_mode, MIYURA_RUN_MODE_REFERENCE);
    CHECK_EQ(ir.snapshot_format, MIYURA_SNAPSHOT_FORMAT_V2);
    CHECK_EQ(ir.state_layout_version, 1u);
    CHECK_EQ(ir.extension_count, 0u);
    CHECK_EQ(ir.flags, MIYURA_IDENTITY_FLAG_V2_COMPATIBLE);
    CHECK_EQ(ir.reserved0, 0u);
    CHECK(std::memcmp(&ir, &il, sizeof ir) == 0);  // legacy entry == create_ex(3, REFERENCE, no extensions)
    CHECK_EQ(ifa.profile_version, 3u);
    CHECK_EQ(ifa.run_mode, MIYURA_RUN_MODE_FAST);
    CHECK_EQ(ifa.snapshot_format, MIYURA_SNAPSHOT_FORMAT_V3);
    CHECK_EQ(ifa.state_layout_version, 1u);
    CHECK_EQ(ifa.flags, 0u);
    const uint32_t n = h.mb.total_chain_nodes();
    const std::vector<uint8_t> a = run_native(ref, n, 90), b = run_native(fast, n, 90), c = run_native(legacy, n, 90);
    CHECK(a == b);
    CHECK(a == c);
    // identity is fixed for the lifetime: unchanged after stepping and reset
    FrameBuilder fb(1, 0);
    fb.finalize();
    CHECK_EQ(miyura_reset(fast, &fb.in, 0u), MIYURA_OK);
    const MiyuraInstanceIdentity ifb = identity_of(fast);
    CHECK(std::memcmp(&ifa, &ifb, sizeof ifa) == 0);
    miyura_destroy(ref);
    miyura_destroy(fast);
    miyura_destroy(legacy);
}

TEST(a21_18_identity_query_arguments) {
    Hanging h;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&h.mb.desc, &inst), MIYURA_OK);
    MiyuraInstanceIdentity id{};
    id.struct_size = sizeof id;
    CHECK_EQ(miyura_query_identity(nullptr, &id), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_query_identity(inst, nullptr), MIYURA_ERR_INVALID_ARG);
    id.struct_size = 31u;
    CHECK_EQ(miyura_query_identity(inst, &id), MIYURA_ERR_STRUCT_SIZE);
    miyura_destroy(inst);
}

// ------------------------------------------------------------------------------------------- handle families
TEST(a21_16_frozen_handles_from_create_ex_and_v1_create_are_one_kind) {
    for (uint32_t pv : {1u, 2u}) {
        for (uint32_t rm : {0u, 1u}) {
            const MiyuraV1InstanceConfig* cfg = v1_fixture_config(pv, rm);
            MiyuraCreateInfo ci = info_frozen(pv, rm, cfg);
            MiyuraInstance* a = nullptr;
            MiyuraInstance* b = nullptr;
            CHECK_EQ(miyura_create_ex(&ci, &a, nullptr), MIYURA_OK);
            CHECK_EQ(miyura_v1_create(cfg, &b), MIYURA_V1_OK);
            if (!a || !b) return;
            const MiyuraInstanceIdentity ia = identity_of(a), ib = identity_of(b);
            CHECK(std::memcmp(&ia, &ib, sizeof ia) == 0);
            CHECK_EQ(ia.profile_version, pv);
            CHECK_EQ(ia.run_mode, rm);
            CHECK_EQ(ia.snapshot_format, MIYURA_SNAPSHOT_FORMAT_SOYOGIST);
            CHECK_EQ(ia.state_layout_version, 0u);
            CHECK_EQ(ia.extension_count, 0u);
            CHECK_EQ(ia.flags, MIYURA_IDENTITY_FLAG_FROZEN_BACKEND);
            uint32_t cnt = 99u;
            CHECK_EQ(miyura_query_extensions(a, nullptr, 0u, &cnt), MIYURA_OK);
            CHECK_EQ(cnt, 0u);
            // both step identically through the v1 family
            for (uint64_t k = 1; k <= 30; ++k) {
                std::vector<uint8_t> oa, ob;
                CHECK_EQ(v1_fixture_step(a, pv, rm, k, &oa), MIYURA_V1_OK);
                CHECK_EQ(v1_fixture_step(b, pv, rm, k, &ob), MIYURA_V1_OK);
                CHECK(oa == ob);
            }
            uint8_t eq = 0;
            CHECK_EQ(miyura_v1_compare_state(a, b, &eq), MIYURA_V1_OK);
            CHECK_EQ(eq, 1u);
            // either destroy entry accepts either
            CHECK_EQ(miyura_v1_destroy(a), MIYURA_V1_OK);
            CHECK_EQ(miyura_destroy(b), MIYURA_OK);
        }
    }
}

TEST(a21_16_2x_calls_refuse_frozen_handles_before_size_checks) {
    MiyuraCreateInfo ci = info_frozen(1u, 0u, v1_fixture_config(1u, 0u));
    MiyuraInstance* f = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &f, nullptr), MIYURA_OK);
    if (!f) return;
    // inputs with wrong struct sizes: the family check comes first
    MiyuraFrameInput in{};
    in.struct_size = 3u;
    MiyuraFrameOutput out{};
    out.struct_size = 3u;
    MiyuraFrameStats stats{};
    stats.struct_size = 3u;
    uint8_t buf[64] = {};
    size_t n = 0u;
    uint32_t pc = 0u, tc = 0u;
    CHECK_EQ(miyura_reset(f, &in, 0u), MIYURA_ERR_WRONG_PROFILE_FAMILY);
    CHECK_EQ(miyura_warmup(f, &in, 1u), MIYURA_ERR_WRONG_PROFILE_FAMILY);
    CHECK_EQ(miyura_step(f, &in, &out), MIYURA_ERR_WRONG_PROFILE_FAMILY);
    CHECK_EQ(miyura_read_stats(f, 0u, -1, &stats), MIYURA_ERR_WRONG_PROFILE_FAMILY);
    CHECK_EQ(miyura_snapshot_size(f, &n), MIYURA_ERR_WRONG_PROFILE_FAMILY);
    CHECK_EQ(miyura_snapshot_save(f, buf, sizeof buf, &n), MIYURA_ERR_WRONG_PROFILE_FAMILY);
    CHECK_EQ(miyura_snapshot_load(f, buf, sizeof buf), MIYURA_ERR_WRONG_PROFILE_FAMILY);
    CHECK_EQ(miyura_read_sheet_debug_mesh(f, 0u, nullptr, 0u, &pc, nullptr, 0u, &tc), MIYURA_ERR_WRONG_PROFILE_FAMILY);
    // NULL checks of the instance's own step (2.0 order: snapshot/stats entry checks) still come first; the frame
    // input's NULL check belongs to frame-input validation and follows the family check
    CHECK_EQ(miyura_snapshot_size(f, nullptr), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_snapshot_save(f, nullptr, 0u, &n), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_read_stats(f, 0u, -1, nullptr), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_step(f, nullptr, &out), MIYURA_ERR_WRONG_PROFILE_FAMILY);
    CHECK_EQ(miyura_step(nullptr, &in, &out), MIYURA_ERR_INVALID_ARG);
    // the handle is still a working frozen handle
    std::vector<uint8_t> o;
    CHECK_EQ(v1_fixture_step(f, 1u, 0u, 1u, &o), MIYURA_V1_OK);
    CHECK_EQ(miyura_destroy(f), MIYURA_OK);
}

TEST(a21_16_v1_calls_refuse_profile3_handles) {
    Hanging h;
    MiyuraInstance* p3 = nullptr;
    CHECK_EQ(miyura_create(&h.mb.desc, &p3), MIYURA_OK);
    if (!p3) return;
    std::vector<uint8_t> o;
    CHECK_EQ(v1_fixture_step(p3, 1u, 0u, 1u, &o), MIYURA_V1_ERR_INVALID_ARGUMENT);
    uint32_t sz = 0u;
    CHECK_EQ(miyura_v1_query_state_size(p3, &sz), MIYURA_V1_ERR_INVALID_ARGUMENT);
    uint8_t eq = 0;
    MiyuraInstance* f = nullptr;
    CHECK_EQ(miyura_v1_create(v1_fixture_config(1u, 0u), &f), MIYURA_V1_OK);
    CHECK_EQ(miyura_v1_compare_state(f, p3, &eq), MIYURA_V1_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_v1_destroy(p3), MIYURA_V1_ERR_INVALID_ARGUMENT);
    // batch: the profile-3 handle is reported at its index
    MiyuraInstance* const list[2] = {f, p3};
    MiyuraV1FrameInput ins[3] = {};
    MiyuraV1FrameOutput outs[3] = {};
    uint32_t first = 0xFFFFFFFFu;
    CHECK_EQ(miyura_v1_step_batch(list, ins, outs, 2u, &first), MIYURA_V1_ERR_INVALID_STRUCT_SIZE);
    CHECK_EQ(first, 0u);  // per-instance checks run in index order: f's empty frame input fails first
    MiyuraInstance* const list2[2] = {p3, f};
    first = 0xFFFFFFFFu;
    CHECK_EQ(miyura_v1_step_batch(list2, ins, outs, 2u, &first), MIYURA_V1_ERR_INVALID_ARGUMENT);
    CHECK_EQ(first, 0u);
    // the backend's duplicate check comes before the per-instance checks, as in 1.x
    MiyuraInstance* const list3[3] = {p3, f, f};
    first = 0xFFFFFFFFu;
    CHECK_EQ(miyura_v1_step_batch(list3, ins, outs, 3u, &first), MIYURA_V1_ERR_DUPLICATE_HANDLE);
    CHECK_EQ(first, 2u);
    // the profile-3 handle survived the refused v1 destroy and still steps on the 2.x side
    const std::vector<uint8_t> r = run_native(p3, h.mb.total_chain_nodes(), 3);
    CHECK(!r.empty());
    CHECK_EQ(miyura_destroy(p3), MIYURA_OK);
    CHECK_EQ(miyura_destroy(f), MIYURA_OK);
}

TEST(a21_16_v1_step_batch_over_the_stack_buffer) {
    // count > 256 takes the bridge's heap-allocated unwrap array; the results match the stack path.
    Hanging h;
    MiyuraInstance* p3 = nullptr;
    CHECK_EQ(miyura_create(&h.mb.desc, &p3), MIYURA_OK);
    if (!p3) return;
    constexpr uint32_t kCount = 257u;
    std::vector<MiyuraInstance*> list(kCount, nullptr);
    std::vector<MiyuraV1FrameInput> ins(kCount);
    std::vector<MiyuraV1FrameOutput> outs(kCount);
    uint32_t first = 0xFFFFFFFFu;
    CHECK_EQ(miyura_v1_step_batch(list.data(), ins.data(), outs.data(), kCount, &first), MIYURA_V1_ERR_NULL_POINTER);
    CHECK_EQ(first, 0u);
    list[0] = p3;  // a profile-3 handle at the first per-instance check: 1.x INVALID_ARGUMENT
    first = 0xFFFFFFFFu;
    CHECK_EQ(miyura_v1_step_batch(list.data(), ins.data(), outs.data(), kCount, &first), MIYURA_V1_ERR_INVALID_ARGUMENT);
    CHECK_EQ(first, 0u);
    list[0] = nullptr;
    list[kCount - 1u] = p3;  // NULL at index 0 is met first
    first = 0xFFFFFFFFu;
    CHECK_EQ(miyura_v1_step_batch(list.data(), ins.data(), outs.data(), kCount, &first), MIYURA_V1_ERR_NULL_POINTER);
    CHECK_EQ(first, 0u);
    CHECK_EQ(miyura_destroy(p3), MIYURA_OK);
}

TEST(a21_16_frozen_backend_is_always_compiled_in) {
    MiyuraCapabilities c{};
    c.struct_size = sizeof c;
    CHECK_EQ(miyura_query_capabilities(&c), MIYURA_OK);
    for (uint32_t i = 0; c.profiles && i < c.profile_count; ++i) {
        const MiyuraProfileInfo& p = c.profiles[i];
        CHECK_EQ(p.backend_kind, p.profile_version == 3u ? MIYURA_BACKEND_NATIVE : MIYURA_BACKEND_FROZEN);
        CHECK_EQ(p.flags, 0u);
    }
    MiyuraV1VersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_v1_query_version(&v), MIYURA_V1_OK);
    CHECK_EQ(v.abi_major, 1u);
}

int main(int argc, char** argv) { return tfw::run_all(argc, argv); }
