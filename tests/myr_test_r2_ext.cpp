// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <vector>

#include "miyura/miyura.h"
#include "runtime/myr_ext_test.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;
namespace xt = miyura::xtest;

namespace {

#define OFF(T, f) static_cast<uint32_t>(offsetof(T, f))
constexpr uint32_t kNoField = MIYURA_ERROR_NO_FIELD;

MiyuraCreateInfo info3(const MiyuraModelDesc* model, const std::vector<MiyuraExtensionSelect>& sel,
                       uint32_t run_mode = MIYURA_RUN_MODE_REFERENCE) {
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = run_mode;
    ci.model = model;
    ci.extension_count = static_cast<uint32_t>(sel.size());
    ci.extensions = sel.empty() ? nullptr : sel.data();
    return ci;
}

MiyuraErrorInfo fresh_err() {
    MiyuraErrorInfo e;
    std::memset(&e, 0xCD, sizeof e);
    e.struct_size = sizeof e;
    return e;
}

std::vector<MiyuraExtensionSelect> sel1(uint32_t id, uint32_t version = 1u) { return {{id, version}}; }

// create_ex must fail with this status / stage / offset / index, and leave *out NULL.
void expect_fail(const MiyuraCreateInfo& ci, MiyuraStatus st, uint32_t stage, uint32_t off, int32_t obj, int line) {
    MiyuraErrorInfo e = fresh_err();
    MiyuraInstance* inst = reinterpret_cast<MiyuraInstance*>(&e);
    const MiyuraStatus got = miyura_create_ex(&ci, &inst, &e);
    if (got != st || e.stage != stage || e.field_offset != off || e.object_index != obj || inst != nullptr) {
        tfw::report_fail(__FILE__, line,
                         "create_ex status " + std::to_string(got) + " stage " + std::to_string(e.stage) + " off " +
                             std::to_string(e.field_offset) + " obj " + std::to_string(e.object_index));
    }
    ++tfw::checks();
    if (got == MIYURA_OK && inst) miyura_destroy(inst);
    // compute_digests runs the same checks
    MiyuraDigestSet d{};
    d.struct_size = sizeof d;
    MiyuraErrorInfo e2 = fresh_err();
    const MiyuraStatus g2 = miyura_compute_digests(&ci, &d, &e2);
    if (g2 != st || e2.stage != stage || e2.field_offset != off || e2.object_index != obj) {
        tfw::report_fail(__FILE__, line, "compute_digests differs: " + std::to_string(g2));
    }
    ++tfw::checks();
}
#define EXPECT_FAIL(ci, st, stage, off, obj) expect_fail(ci, st, stage, off, obj, __LINE__)

MiyuraInstance* make(const MiyuraModelDesc* d, const std::vector<MiyuraExtensionSelect>& sel,
                     const MiyuraExtensionParamSet* ps = nullptr, uint32_t run_mode = MIYURA_RUN_MODE_REFERENCE) {
    MiyuraCreateInfo ci = info3(d, sel, run_mode);
    ci.ext_params = ps;
    MiyuraInstance* inst = nullptr;
    const MiyuraStatus st = miyura_create_ex(&ci, &inst, nullptr);
    CHECK_EQ(st, MIYURA_OK);
    return inst;
}

MiyuraDigestSet digests_of(const MiyuraInstance* inst) {
    MiyuraDigestSet d{};
    d.struct_size = sizeof d;
    CHECK_EQ(miyura_query_digests(inst, &d), MIYURA_OK);
    return d;
}

struct Hanging {
    ModelBuilder mb;
    explicit Hanging(uint32_t chains = 1u, uint32_t nodes = 5u) {
        for (uint32_t c = 0; c < chains; ++c) mb.add_hanging_chain(nodes, 0.05f);
    }
};

// A parameter block of 32-bit words; the first one is the size.
struct Block {
    std::vector<uint32_t> w;
    Block(std::initializer_list<uint32_t> words) : w(words) {}
    static Block f(uint32_t a, uint32_t b, float x, uint32_t c) { return Block{a, b, tfw::fbits(x), c}; }
};
struct ParamSet {
    std::vector<MiyuraExtensionParams> items;
    MiyuraExtensionParamSet set{};
    void add(uint32_t id, const Block& b) {
        MiyuraExtensionParams p{};
        p.struct_size = sizeof p;
        p.id = id;
        p.params_bytes = static_cast<uint32_t>(b.w.size() * 4u);
        p.params = b.w.data();
        items.push_back(p);
    }
    const MiyuraExtensionParamSet* get() {
        set.struct_size = sizeof set;
        set.count = static_cast<uint32_t>(items.size());
        set.items = items.empty() ? nullptr : items.data();
        return &set;
    }
};

}  // namespace

// ------------------------------------------------------------------------------------------- registry
TEST(r2_caps_list_the_fixtures_in_order) {
    MiyuraCapabilities c{};
    c.struct_size = sizeof c;
    CHECK_EQ(miyura_query_capabilities(&c), MIYURA_OK);
    // the built-in extensions (version 2, ids below 0x1000), then 29 fixtures: 13 E-*, REC, MOVE-A..D, HIST, SCR,
    // BADP, BLK, 6 V-*, F-PROF
    uint32_t builtin = 0u;
    while (builtin < c.extension_count && c.extensions[builtin].id < 0x1000u) ++builtin;
    CHECK(builtin >= 1u);
    CHECK_EQ(c.extension_count, builtin + 29u);
    bool saw_badp = false, saw_blk = false, saw_bx1 = false, saw_hist = false;
    for (uint32_t i = 0; i < c.extension_count; ++i) {
        const MiyuraExtensionInfo& x = c.extensions[i];
        CHECK_EQ(x.version, i < builtin ? 2u : 1u);
        if (i) CHECK(x.id > c.extensions[i - 1u].id);
        if (x.id == xt::kBadp) {
            saw_badp = true;
            CHECK(x.flags & MIYURA_EXT_INFO_PARAMS_REQUIRED);
        }
        if (x.id == xt::kBlk) {
            saw_blk = true;
            CHECK(x.flags & MIYURA_EXT_INFO_FRAME_BLOCKS);
        }
        if (x.id == xt::kE0 + 6u) {  // E-BX1
            saw_bx1 = true;
            CHECK(x.flags & MIYURA_EXT_INFO_BARRIER);
        }
        if (x.id == xt::kHist) {
            saw_hist = true;
            CHECK_EQ(x.state_class, MIYURA_EXT_STATE_HISTORY);
            CHECK(x.flags & MIYURA_EXT_INFO_HOT_PARAMS);
        }
        if (x.id == xt::kFProf) CHECK_EQ(x.profile_mask, 1u << 4);
        else CHECK_EQ(x.profile_mask, 1u << 3);
    }
    CHECK(saw_badp && saw_blk && saw_bx1 && saw_hist);
    // two calls give the same table
    MiyuraCapabilities c2{};
    c2.struct_size = sizeof c2;
    CHECK_EQ(miyura_query_capabilities(&c2), MIYURA_OK);
    CHECK(c2.extensions == c.extensions && c2.extension_count == c.extension_count);
}

// ------------------------------------------------------------------------------------------- selection
TEST(r2_selection_rules_entry_by_entry) {
    Hanging h;
    const MiyuraModelDesc* d = &h.mb.desc;
    const uint32_t F1 = xt::kE0, F2 = xt::kE0 + 1u;
    struct Row {
        std::vector<MiyuraExtensionSelect> sel;
        int32_t index;  // -1: OK
    } rows[] = {
        {{{0u, 1u}}, 0},
        {{{0xFFFFFFFFu, 1u}}, 0},
        {{{0x1000u, 1u}}, 0},
        {{{0x7FFFFFFFu, 1u}}, 0},
        {{{0x80000000u, 1u}}, 0},              // rule 5 (test build: rule 3 off)
        {{{F1, 1u}}, -1},                      // registered fixture
        {{{F1, 2u}}, 0},                       // rule 5: no such version
        {{{F2, 1u}, {F1, 1u}}, 1},
        {{{F1, 1u}, {F1, 1u}}, 1},
        {{{2u, 1u}}, 0},                       // X2 is registered as version 2 only: rule 5
        {{{2u, 2u}}, -1},                      // built-in X2 v2 (neutral default block)
        {{{1u, 1u}, {0u, 1u}}, 0},             // entry by entry: entry 0 fails rule 5 before entry 1's rule 1
        {{{0x80000000u, 1u}, {0u, 1u}}, 0},
        {{{F1, 1u}, {0x1000u, 1u}}, 1},        // rule 2 on entry 1
        {{{xt::kFProf, 1u}}, 0},
    };
    for (const Row& r : rows) {
        MiyuraCreateInfo ci = info3(d, r.sel);
        if (r.index < 0) {
            MiyuraInstance* inst = nullptr;
            CHECK_EQ(miyura_create_ex(&ci, &inst, nullptr), MIYURA_OK);
            miyura_destroy(inst);
        } else {
            EXPECT_FAIL(ci, MIYURA_ERR_UNSUPPORTED_EXTENSION, MIYURA_STAGE_EXTENSION, kNoField, r.index);
        }
    }
    MiyuraCreateInfo ci = info3(d, {});
    ci.extension_count = 1u;
    EXPECT_FAIL(ci, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_EXTENSION, OFF(MiyuraCreateInfo, extensions), -1);
}

TEST(r2_identity_reports_the_selection) {
    Hanging h;
    MiyuraInstance* inst = make(&h.mb.desc, {{xt::kE0, 1u}, {xt::kRec, 1u}});
    MiyuraInstanceIdentity id{};
    id.struct_size = sizeof id;
    CHECK_EQ(miyura_query_identity(inst, &id), MIYURA_OK);
    CHECK_EQ(id.extension_count, 2u);
    CHECK_EQ(id.snapshot_format, MIYURA_SNAPSHOT_FORMAT_V3);
    CHECK_EQ(id.flags & MIYURA_IDENTITY_FLAG_V2_COMPATIBLE, 0u);
    MiyuraExtensionSelect out[2];
    uint32_t n = 0u;
    CHECK_EQ(miyura_query_extensions(inst, out, 2u, &n), MIYURA_OK);
    CHECK_EQ(n, 2u);
    CHECK_EQ(out[1].id, xt::kRec);
    miyura_destroy(inst);
}

// ------------------------------------------------------------------------------------------- parameter sets
TEST(r2_param_set_structure_and_contents) {
    Hanging h;
    const MiyuraModelDesc* d = &h.mb.desc;
    const auto badp = sel1(xt::kBadp);
    using PS = MiyuraExtensionParamSet;
    using PI = MiyuraExtensionParams;
    // required block missing
    EXPECT_FAIL(info3(d, badp), MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_EXTENSION, kNoField, 0);
    const Block good = Block::f(12u, 0u, 1.0f, 0u);
    Block good12{12u, 0u, tfw::fbits(1.0f)};
    // set size
    {
        ParamSet ps;
        ps.add(xt::kBadp, good12);
        MiyuraCreateInfo ci = info3(d, badp);
        ci.ext_params = ps.get();
        ps.set.struct_size = 24u;
        EXPECT_FAIL(ci, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_STRUCT_SIZE, OFF(PS, struct_size), -1);
    }
    // count without items; count 0 with items
    {
        ParamSet ps;
        MiyuraCreateInfo ci = info3(d, badp);
        ci.ext_params = ps.get();
        ps.set.count = 1u;
        EXPECT_FAIL(ci, MIYURA_ERR_INVALID_ARG, MIYURA_STAGE_EXTENSION, OFF(PS, items), -1);
        PI dummy{};
        ps.set.count = 0u;
        ps.set.items = &dummy;
        EXPECT_FAIL(ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_EXTENSION, OFF(PS, items), -1);
    }
    auto item_case = [&](void (*edit)(ParamSet&), MiyuraStatus st, uint32_t off, int32_t k, int line) {
        ParamSet ps;
        ps.add(xt::kBadp, good12);
        edit(ps);
        MiyuraCreateInfo ci = info3(d, badp);
        ci.ext_params = ps.get();
        expect_fail(ci, st, MIYURA_STAGE_EXTENSION, off, k, line);
    };
    item_case([](ParamSet& p) { p.items[0].struct_size = 32u; }, MIYURA_ERR_STRUCT_SIZE, OFF(PI, struct_size), 0, __LINE__);
    item_case([](ParamSet& p) { p.items[0].reserved0 = 1u; }, MIYURA_ERR_VALIDATION_FAILED, OFF(PI, reserved0), 0, __LINE__);
    item_case([](ParamSet& p) { p.items[0].params = nullptr; }, MIYURA_ERR_INVALID_ARG, OFF(PI, params), 0, __LINE__);
    item_case([](ParamSet& p) { p.items[0].params_bytes = 16u; }, MIYURA_ERR_STRUCT_SIZE, OFF(PI, params_bytes), 0, __LINE__);
    item_case([](ParamSet& p) { p.items[0].id = xt::kE0; }, MIYURA_ERR_VALIDATION_FAILED, OFF(PI, id), 0, __LINE__);
    item_case([](ParamSet& p) { p.items.push_back(p.items[0]); }, MIYURA_ERR_VALIDATION_FAILED, OFF(PI, id), 1, __LINE__);
    // contents (BADP order): size, fail, x
    {
        const Block b16 = Block::f(16u, 0u, 1.0f, 0u);
        ParamSet ps;
        ps.add(xt::kBadp, b16);
        MiyuraCreateInfo ci = info3(d, badp);
        ci.ext_params = ps.get();
        EXPECT_FAIL(ci, MIYURA_ERR_STRUCT_SIZE, MIYURA_STAGE_EXTENSION, 0u, 0);
    }
    {
        Block b{12u, 1u, tfw::fbits(std::nanf(""))};
        ParamSet ps;
        ps.add(xt::kBadp, b);
        MiyuraCreateInfo ci = info3(d, badp);
        ci.ext_params = ps.get();
        EXPECT_FAIL(ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_EXTENSION, 4u, 0);
    }
    {
        Block b{12u, 0u, tfw::fbits(INFINITY)};
        ParamSet ps;
        ps.add(xt::kBadp, b);
        MiyuraCreateInfo ci = info3(d, badp);
        ci.ext_params = ps.get();
        EXPECT_FAIL(ci, MIYURA_ERR_NON_FINITE_INPUT, MIYURA_STAGE_EXTENSION, 8u, 0);
    }
    // the content index is the extension's index in the selection
    {
        Block bad{16u, 1u, 0u, 0u};
        ParamSet ps;
        ps.add(xt::kMoveA, bad);
        MiyuraCreateInfo ci = info3(d, {{xt::kE0, 1u}, {xt::kMoveA, 1u}});
        ci.ext_params = ps.get();
        EXPECT_FAIL(ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_EXTENSION, 4u, 1);
    }
    // a good block
    {
        ParamSet ps;
        ps.add(xt::kBadp, good12);
        MiyuraCreateInfo ci = info3(d, badp);
        ci.ext_params = ps.get();
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create_ex(&ci, &inst, nullptr), MIYURA_OK);
        MiyuraDigestSet a = digests_of(inst), b{};
        b.struct_size = sizeof b;
        CHECK_EQ(miyura_compute_digests(&ci, &b, nullptr), MIYURA_OK);
        CHECK(std::memcmp(&a, &b, sizeof a) == 0);
        miyura_destroy(inst);
    }
    (void)good;
    // reserved0 of the create info
    MiyuraCreateInfo ci = info3(d, {});
    ci.reserved0 = 1u;
    EXPECT_FAIL(ci, MIYURA_ERR_VALIDATION_FAILED, MIYURA_STAGE_ARGUMENT, OFF(MiyuraCreateInfo, reserved0), -1);
    // profiles 1 and 2 take no parameter set (checked before the frozen config's size)
    for (uint32_t pv : {1u, 2u}) {
        ParamSet ps;
        uint8_t cfg[8] = {};
        MiyuraCreateInfo fi{};
        fi.struct_size = sizeof fi;
        fi.profile_version = pv;
        fi.legacy_config = cfg;
        fi.legacy_config_size = 1u;
        fi.ext_params = ps.get();
        MiyuraErrorInfo e = fresh_err();
        MiyuraInstance* inst = nullptr;
        CHECK_EQ(miyura_create_ex(&fi, &inst, &e), MIYURA_ERR_VALIDATION_FAILED);
        CHECK_EQ(e.stage, MIYURA_STAGE_ARGUMENT);
        CHECK_EQ(e.field_offset, OFF(MiyuraCreateInfo, ext_params));
    }
}

// An empty parameter set is the same as none; a set with no selection is checked for structure only.
TEST(r2_param_set_empty_is_none) {
    Hanging h;
    ParamSet ps;
    MiyuraInstance* a = make(&h.mb.desc, {}, ps.get());
    MiyuraInstance* b = make(&h.mb.desc, {});
    MiyuraDigestSet da = digests_of(a), db = digests_of(b);
    CHECK(std::memcmp(&da, &db, sizeof da) == 0);
    MiyuraInstanceIdentity id{};
    id.struct_size = sizeof id;
    CHECK_EQ(miyura_query_identity(a, &id), MIYURA_OK);
    CHECK(id.flags & MIYURA_IDENTITY_FLAG_V2_COMPATIBLE);
    miyura_destroy(a);
    miyura_destroy(b);
}

// ------------------------------------------------------------------------------------------- digests
TEST(r2_digests_follow_the_field_classes) {
    Hanging h;
    const MiyuraModelDesc* d = &h.mb.desc;
    MiyuraInstance* none = make(d, {});
    const MiyuraDigestSet d_none = digests_of(none);
    miyura_destroy(none);

    MiyuraInstance* omitted = make(d, sel1(xt::kMoveA));
    const MiyuraDigestSet d_omit = digests_of(omitted);
    miyura_destroy(omitted);
    // model_v2 never changes; config carries the selection
    CHECK(std::memcmp(d_omit.model_v2, d_none.model_v2, 32) == 0);
    CHECK(std::memcmp(d_omit.config, d_none.config, 32) != 0);

    ParamSet given;
    const Block def = Block::f(16u, 0u, 0.0f, 0u);
    given.add(xt::kMoveA, def);
    MiyuraInstance* explicit_def = make(d, sel1(xt::kMoveA), given.get());
    const MiyuraDigestSet d_def = digests_of(explicit_def);
    miyura_destroy(explicit_def);
    CHECK(std::memcmp(&d_def, &d_omit, sizeof d_def) == 0);  // explicit default == omitted

    ParamSet moved;
    const Block dy = Block::f(16u, 0u, 0.25f, 0u);
    moved.add(xt::kMoveA, dy);
    MiyuraInstance* m = make(d, sel1(xt::kMoveA), moved.get());
    const MiyuraDigestSet d_dy = digests_of(m);
    miyura_destroy(m);
    CHECK(std::memcmp(d_dy.params, d_omit.params, 32) != 0);
    CHECK(std::memcmp(d_dy.topology, d_omit.topology, 32) == 0);
    CHECK(std::memcmp(d_dy.config, d_omit.config, 32) == 0);
    CHECK(std::memcmp(d_dy.model_v2, d_omit.model_v2, 32) == 0);

    // a C-class word (HIST nan_at_fc) moves config only
    ParamSet c1;
    const Block hc = Block::f(16u, 5u, 1.0f, 0u);
    c1.add(xt::kHist, hc);
    MiyuraInstance* h0 = make(d, sel1(xt::kHist));
    MiyuraInstance* h1 = make(d, sel1(xt::kHist), c1.get());
    const MiyuraDigestSet a = digests_of(h0), b = digests_of(h1);
    CHECK(std::memcmp(a.config, b.config, 32) != 0);
    CHECK(std::memcmp(a.params, b.params, 32) == 0);
    CHECK(std::memcmp(a.topology, b.topology, 32) == 0);
    miyura_destroy(h0);
    miyura_destroy(h1);
}

TFW_MAIN()
