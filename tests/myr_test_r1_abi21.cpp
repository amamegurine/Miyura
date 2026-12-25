// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0

#include <cstdint>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

// Runs a hanging chain for n frames and returns the outputs plus the final snapshot.
std::vector<uint8_t> run_chain(uint32_t desc_minor, uint32_t frames) {
    ModelBuilder mb;
    mb.add_hanging_chain(6, 0.05f);
    mb.desc.abi_minor = desc_minor;
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    std::vector<uint8_t> out;
    if (!inst) return out;
    FrameBuilder fb(1, 0);
    OutputBuffer ob(mb.total_chain_nodes());
    for (uint32_t k = 0; k < frames; ++k) {
        fb.roots[0] = mat_rot_y(0.02 * k, 0.01f * static_cast<float>(k), 0.0f, 0.0f);
        fb.finalize();
        CHECK_EQ(miyura_step(inst, &fb.in, &ob.out), MIYURA_OK);
        tfw::append_bytes(out, ob.chain_mats.data(), ob.chain_mats.size());
    }
    size_t n = 0u, w = 0u;
    CHECK_EQ(miyura_snapshot_size(inst, &n), MIYURA_OK);
    std::vector<uint8_t> snap(n);
    CHECK_EQ(miyura_snapshot_save(inst, snap.data(), n, &w), MIYURA_OK);
    out.insert(out.end(), snap.begin(), snap.end());
    miyura_destroy(inst);
    return out;
}

}  // namespace

TEST(a21_06_version_reports_minor_1_and_keeps_2_0_bits) {
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    CHECK_EQ(miyura_query_version(&v), MIYURA_OK);
    CHECK_EQ(v.abi_major, 2u);
    CHECK_EQ(v.abi_minor, 1u);
    const uint32_t bits20 = MIYURA_FEATURE_CHAIN_SOLVER | MIYURA_FEATURE_SWEPT_CCD | MIYURA_FEATURE_UNIFIED_GROUND |
                            MIYURA_FEATURE_SHEET_SOLVER;
    CHECK_EQ(v.feature_flags & bits20, bits20);
    // bit 8 (extension parameter blocks) and later bits are additions of the 0.x extension framework; bit 12 is
    // the extension statistics (C-1)
    CHECK_EQ(v.feature_flags & ~0x1FFFu, 0u);
    CHECK(v.feature_flags & MIYURA_FEATURE_EXTENSION_STATS);
    CHECK(v.feature_flags & MIYURA_FEATURE_EXTENSION_PARAMS);
}

TEST(a21_17_capabilities_list_three_profiles_and_no_extensions) {
    MiyuraCapabilities c{};
    CHECK_EQ(miyura_query_capabilities(nullptr), MIYURA_ERR_INVALID_ARG);
    c.struct_size = 47;
    CHECK_EQ(miyura_query_capabilities(&c), MIYURA_ERR_STRUCT_SIZE);
    c.struct_size = 49;
    CHECK_EQ(miyura_query_capabilities(&c), MIYURA_ERR_STRUCT_SIZE);
    std::memset(&c, 0xCD, sizeof c);
    c.struct_size = sizeof c;
    CHECK_EQ(miyura_query_capabilities(&c), MIYURA_OK);
    CHECK_EQ(c.abi_major, 2u);
    CHECK_EQ(c.abi_minor, 1u);
    CHECK_EQ(c.profile_count, 3u);
    // the built-in extensions (ids below 0x1000, version 2), then in the test build the fixtures (all flagged
    // TEST_FIXTURE, private id range); ascending throughout. test_rig_r1_abi21 checks the public side.
    CHECK(c.extension_count > 0u);
    CHECK(c.extensions != nullptr);
    for (uint32_t i = 0; c.extensions && i < c.extension_count; ++i) {
        const bool builtin = c.extensions[i].id < 0x1000u;
        CHECK(builtin != ((c.extensions[i].flags & MIYURA_EXT_INFO_TEST_FIXTURE) != 0u));
        CHECK(builtin || (c.extensions[i].id >= 0xFFF00000u && c.extensions[i].id <= 0xFFF0FFFFu));
        if (i > 0u) CHECK(c.extensions[i].id > c.extensions[i - 1u].id);
        CHECK_EQ(c.extensions[i].reserved0, 0u);
    }
    CHECK_EQ(c.reserved0, 0u);
    CHECK(c.profiles != nullptr);
    // the core tests link the test build (fixtures on), which is not a public build
    CHECK_EQ(c.flags & MIYURA_CAPS_FLAG_PUBLIC_BUILD, 0u);
    for (uint32_t i = 0; c.profiles && i < 3u; ++i) {
        CHECK_EQ(c.profiles[i].profile_version, i + 1u);
        CHECK_EQ(c.profiles[i].run_mode_mask, 3u);
        CHECK_EQ(c.profiles[i].backend_kind, i < 2u ? MIYURA_BACKEND_FROZEN : MIYURA_BACKEND_NATIVE);
        CHECK_EQ(c.profiles[i].flags, 0u);
    }
}

TEST(a21_05_desc_minor_0_and_1_run_bit_identically_and_minor_2_is_refused) {
    const std::vector<uint8_t> a = run_chain(0u, 40u);
    const std::vector<uint8_t> b = run_chain(1u, 40u);
    long where = 0;
    CHECK(tfw::bytes_equal(a, b, &where));
    ModelBuilder mb;
    mb.add_hanging_chain(4, 0.05f);
    MiyuraInstance* inst = reinterpret_cast<MiyuraInstance*>(&mb);
    mb.desc.abi_minor = 2u;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_ERR_UNSUPPORTED_VERSION);
    CHECK(inst == nullptr);
    mb.desc.abi_minor = 1u;
    mb.desc.abi_major = 3u;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_ERR_UNSUPPORTED_VERSION);
}

TEST(sn_11_v2_snapshot_header_minor_stays_0) {
    const std::vector<uint8_t> a = run_chain(1u, 3u);
    ModelBuilder mb;
    mb.add_hanging_chain(6, 0.05f);
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    size_t n = 0u;
    CHECK_EQ(miyura_snapshot_size(inst, &n), MIYURA_OK);
    CHECK(a.size() >= n);
    const uint8_t* snap = a.data() + (a.size() - n);
    uint32_t ver = 0, maj = 0, minor = 0xFFFFFFFFu;
    std::memcpy(&ver, snap + 8, 4);
    std::memcpy(&maj, snap + 12, 4);
    std::memcpy(&minor, snap + 16, 4);
    CHECK_EQ(ver, 2u);
    CHECK_EQ(maj, 2u);
    CHECK_EQ(minor, 0u);
    miyura_destroy(inst);
}

TEST(a21_18_19_identity_and_extensions_of_a_2_0_created_instance) {
    ModelBuilder mb;
    mb.add_hanging_chain(4, 0.05f);
    MiyuraInstance* inst = nullptr;
    CHECK_EQ(miyura_create(&mb.desc, &inst), MIYURA_OK);
    MiyuraInstanceIdentity id{};
    CHECK_EQ(miyura_query_identity(nullptr, &id), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_query_identity(inst, nullptr), MIYURA_ERR_INVALID_ARG);
    id.struct_size = 31;
    CHECK_EQ(miyura_query_identity(inst, &id), MIYURA_ERR_STRUCT_SIZE);
    id.struct_size = sizeof id;
    CHECK_EQ(miyura_query_identity(inst, &id), MIYURA_OK);
    CHECK_EQ(id.profile_version, 3u);
    CHECK_EQ(id.run_mode, MIYURA_RUN_MODE_REFERENCE);
    CHECK_EQ(id.snapshot_format, MIYURA_SNAPSHOT_FORMAT_V2);
    CHECK_EQ(id.state_layout_version, 1u);
    CHECK_EQ(id.extension_count, 0u);
    CHECK_EQ(id.flags, MIYURA_IDENTITY_FLAG_V2_COMPATIBLE);
    CHECK_EQ(id.reserved0, 0u);

    uint32_t count = 77u;
    CHECK_EQ(miyura_query_extensions(nullptr, nullptr, 0u, &count), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_query_extensions(inst, nullptr, 0u, nullptr), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_query_extensions(inst, nullptr, 1u, &count), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(miyura_query_extensions(inst, nullptr, 0u, &count), MIYURA_OK);
    CHECK_EQ(count, 0u);
    MiyuraExtensionSelect sel[2] = {{5u, 6u}, {7u, 8u}};
    count = 77u;
    CHECK_EQ(miyura_query_extensions(inst, sel, 2u, &count), MIYURA_OK);
    CHECK_EQ(count, 0u);
    CHECK_EQ(sel[0].id, 5u);  // nothing written beyond the selection
    miyura_destroy(inst);
}

TEST(a21_04_new_structure_sizes) {
    CHECK_EQ(sizeof(MiyuraCreateInfo), 64u);
    CHECK_EQ(sizeof(MiyuraExtensionSelect), 8u);
    CHECK_EQ(sizeof(MiyuraErrorInfo), 48u);
    CHECK_EQ(sizeof(MiyuraCapabilities), 48u);
    CHECK_EQ(sizeof(MiyuraProfileInfo), 16u);
    CHECK_EQ(sizeof(MiyuraExtensionInfo), 24u);
    CHECK_EQ(sizeof(MiyuraInstanceIdentity), 32u);
    CHECK_EQ(sizeof(MiyuraDigestSet), 144u);
    CHECK_EQ(sizeof(MiyuraStateCompare), 32u);
    CHECK_EQ(sizeof(MiyuraSnapshotLoadReport), 16u);
    CHECK_EQ(MIYURA_ERR_UNSUPPORTED_PROFILE, 9);
    CHECK_EQ(MIYURA_ERR_LEGACY_BACKEND_REJECTED, 15);
}

TFW_MAIN()
