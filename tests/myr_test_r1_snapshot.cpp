// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "common/myr_sha256.h"
#include "miyura/miyura.h"
#include "miyura/miyura_v1.h"
#include "r1_scene.h"
#include "state/myr_base_state.h"
#include "state/myr_instance.h"
#include "test_util.h"
#include "tfw.h"
#include "v1_fixture.h"

using namespace tu2;

namespace {

using Bytes = std::vector<uint8_t>;

uint32_t rd32(const Bytes& b, size_t o) {
    uint32_t v;
    std::memcpy(&v, b.data() + o, 4);
    return v;
}
uint64_t rd64(const Bytes& b, size_t o) {
    uint64_t v;
    std::memcpy(&v, b.data() + o, 8);
    return v;
}
void wr32(Bytes& b, size_t o, uint32_t v) { std::memcpy(b.data() + o, &v, 4); }
void wr64(Bytes& b, size_t o, uint64_t v) { std::memcpy(b.data() + o, &v, 8); }
void rehash(Bytes& b) { miyura::sha256(b.data(), b.size() - 32u, b.data() + b.size() - 32u); }

MiyuraInstance* make(const MiyuraModelDesc* d, uint32_t run_mode) {
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_3;
    ci.run_mode = run_mode;
    ci.model = d;
    MiyuraInstance* p = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &p, nullptr), MIYURA_OK);
    return p;
}

void run(MiyuraInstance* p, uint32_t from, uint32_t to, Bytes* rec = nullptr) {
    FrameBuilder fb(3, 2);
    std::vector<float> chain(64u * 16u, 0.0f), sheet(64u * 16u, 0.0f);
    MiyuraFrameOutput out{};
    out.struct_size = sizeof out;
    out.chain_node_capacity = 64u;
    out.sheet_bone_capacity = 64u;
    out.out_chain_transforms_4x4 = chain.data();
    out.out_sheet_bone_transforms_4x4 = sheet.data();
    for (uint32_t k = from; k < to; ++k) {
        all_kinds_frame(fb, k);
        CHECK_EQ(miyura_step(p, &fb.in, &out), MIYURA_OK);
        if (rec) {
            rec->insert(rec->end(), reinterpret_cast<uint8_t*>(chain.data()),
                        reinterpret_cast<uint8_t*>(chain.data() + chain.size()));
            rec->insert(rec->end(), reinterpret_cast<uint8_t*>(sheet.data()),
                        reinterpret_cast<uint8_t*>(sheet.data() + sheet.size()));
        }
    }
}

Bytes save(const MiyuraInstance* p) {
    size_t n = 0, w = 0;
    CHECK_EQ(miyura_snapshot_size(p, &n), MIYURA_OK);
    Bytes b(n);
    CHECK_EQ(miyura_snapshot_save(p, b.data(), n, &w), MIYURA_OK);
    CHECK_EQ(w, n);
    return b;
}

Bytes stats(const MiyuraInstance* p) {
    Bytes b;
    MiyuraFrameStats s;
    for (int i = -1; i < 2; ++i) {
        std::memset(&s, 0, sizeof s);
        s.struct_size = sizeof s;
        const uint32_t kind = i < 0 ? MIYURA_BODY_KIND_ALL : MIYURA_BODY_KIND_CHAIN;
        CHECK_EQ(miyura_read_stats(p, kind, i, &s), MIYURA_OK);
        b.insert(b.end(), reinterpret_cast<uint8_t*>(&s), reinterpret_cast<uint8_t*>(&s) + sizeof s);
    }
    return b;
}

bool same_state(const MiyuraInstance* a, const MiyuraInstance* b) {
    MiyuraStateCompare r{};
    r.struct_size = sizeof r;
    return miyura_compare_state(a, b, &r) == MIYURA_OK && r.equal == 1u;
}

// One refused load: status, stage, field offset, and nothing changed (state bytes, stats, report).
void expect_refused(MiyuraInstance* p, const Bytes& buf, MiyuraStatus st, uint32_t field, int line,
                    size_t size_override = SIZE_MAX) {
    const Bytes s0 = save(p), t0 = stats(p);
    const size_t n = size_override == SIZE_MAX ? buf.size() : size_override;
    ++tfw::checks();
    const MiyuraStatus plain = miyura_snapshot_load(p, buf.data(), n);
    if (plain != st)
        tfw::report_fail(__FILE__, line, "load " + std::to_string(plain) + " want " + std::to_string(st));
    MiyuraErrorInfo e;
    std::memset(&e, 0xCD, sizeof e);
    e.struct_size = sizeof e;
    MiyuraSnapshotLoadReport rep;
    std::memset(&rep, 0xEE, sizeof rep);
    rep.struct_size = sizeof rep;
    const MiyuraSnapshotLoadReport rep0 = rep;
    const MiyuraStatus ex = miyura_snapshot_load_ex(p, buf.data(), n, &rep, &e);
    ++tfw::checks();
    if (ex != st || e.status != st || e.stage != MIYURA_STAGE_SNAPSHOT || e.field_offset != field)
        tfw::report_fail(__FILE__, line,
                         "load_ex " + std::to_string(ex) + " stage " + std::to_string(e.stage) + " field " +
                             std::to_string(e.field_offset) + " want field " + std::to_string(field));
    ++tfw::checks();
    if (std::memcmp(&rep, &rep0, sizeof rep) != 0) tfw::report_fail(__FILE__, line, "report written on failure");
    ++tfw::checks();
    if (save(p) != s0 || stats(p) != t0) tfw::report_fail(__FILE__, line, "instance changed by a refused load");
}
#define REFUSED(p, buf, st, field) expect_refused(p, buf, st, field, __LINE__)
#define REFUSED_N(p, buf, n, st, field) expect_refused(p, buf, st, field, __LINE__, n)
const uint32_t NOF = MIYURA_ERROR_NO_FIELD;

struct Fast {
    AllKinds k;
    MiyuraInstance* a = nullptr;  // writer
    MiyuraInstance* b = nullptr;  // target
    Bytes v3;
    Fast() {
        a = make(&k.desc(), MIYURA_RUN_MODE_FAST);
        b = make(&k.desc(), MIYURA_RUN_MODE_FAST);
        if (!a || !b) return;
        run(a, 0, 24);
        run(b, 0, 5);  // a different state, so a successful load is visible
        v3 = save(a);
    }
    ~Fast() {
        if (a) miyura_destroy(a);
        if (b) miyura_destroy(b);
    }
    size_t base() const { return a->layout.persistent_bytes; }
    // sheet contacts between the extension area and the trailer: a normal and a hit byte per particle, padded to 8
    size_t contacts() const { return (a->model.total_sheet_particles * 13u + 7u) / 8u * 8u; }
};

}  // namespace

// ------------------------------------------------------------------------------------------------
TEST(sn_02_v2_for_compatible_instances_only) {
    AllKinds k;
    MiyuraInstance* old = nullptr;
    CHECK_EQ(miyura_create(&k.desc(), &old), MIYURA_OK);
    MiyuraInstance* ex = make(&k.desc(), MIYURA_RUN_MODE_REFERENCE);
    MiyuraInstance* fast = make(&k.desc(), MIYURA_RUN_MODE_FAST);
    if (!old || !ex || !fast) return;
    run(old, 0, 10);
    run(ex, 0, 10);
    run(fast, 0, 10);
    const Bytes s_old = save(old), s_ex = save(ex), s_fast = save(fast);
    CHECK(s_old == s_ex);  // create and create_ex(profile 3, REFERENCE, no extensions) write the same v2 bytes
    CHECK_EQ(rd32(s_old, 8), 2u);
    CHECK_EQ(rd32(s_old, 16), 0u);  // v2 header minor 0
    CHECK_EQ(s_old.size(), 64u + old->layout.persistent_bytes + 32u);
    CHECK_EQ(rd32(s_fast, 8), 3u);
    miyura_destroy(old);
    miyura_destroy(ex);
    miyura_destroy(fast);
}

TEST(sn_30_v3_header) {
    Fast f;
    if (!f.a) return;
    const Bytes& v = f.v3;
    MiyuraDigestSet d{};
    d.struct_size = sizeof d;
    CHECK_EQ(miyura_query_digests(f.a, &d), MIYURA_OK);
    CHECK(std::memcmp(v.data(), "MIYURAST", 8) == 0);
    CHECK_EQ(rd32(v, 8), 3u);
    CHECK_EQ(rd32(v, 12), 192u);
    CHECK_EQ(rd32(v, 16), 2u);
    CHECK_EQ(rd32(v, 20), static_cast<uint32_t>(MIYURA_ABI_MINOR));
    CHECK_EQ(rd32(v, 24), 3u);
    CHECK_EQ(rd32(v, 28), MIYURA_RUN_MODE_FAST);
    CHECK_EQ(rd32(v, 32), 1u);
    CHECK_EQ(rd32(v, 36), 1u);  // bit 0: the snapshot has a sheet contact area
    CHECK_EQ(rd64(v, 40), static_cast<uint64_t>(v.size()));
    CHECK_EQ(rd64(v, 48), static_cast<uint64_t>(f.base()));
    CHECK_EQ(rd32(v, 56), 0u);
    CHECK_EQ(rd32(v, 60), 0u);
    CHECK(f.contacts() > 0u);
    CHECK_EQ(v.size(), 192u + f.base() + 0u + f.contacts() + 32u);
    CHECK(std::memcmp(v.data() + 64, d.topology, 32) == 0);
    CHECK(std::memcmp(v.data() + 96, d.config, 32) == 0);
    CHECK(std::memcmp(v.data() + 128, d.params, 32) == 0);
    CHECK(std::memcmp(v.data() + 160, d.model_v2, 32) == 0);
    CHECK(std::memcmp(v.data() + 192, f.a->block, f.base()) == 0);  // base state = persistent region
    uint8_t h[32];
    miyura::sha256(v.data(), v.size() - 32u, h);
    CHECK(std::memcmp(h, v.data() + v.size() - 32u, 32) == 0);
    // buffer too small, then exact
    size_t w = 0;
    Bytes small(v.size() - 1u);
    CHECK_EQ(miyura_snapshot_save(f.a, small.data(), small.size(), &w), MIYURA_ERR_BUFFER_TOO_SMALL);
    // no sheet: no contact area and flags 0
    AllKinds bare;
    bare.sheet = false;
    MiyuraInstance* p = make(&bare.desc(), MIYURA_RUN_MODE_FAST);
    if (!p) return;
    run(p, 0, 3);
    const Bytes b = save(p);
    CHECK_EQ(rd32(b, 36), 0u);
    CHECK_EQ(b.size(), 192u + p->layout.persistent_bytes + 32u);
    CHECK_EQ(miyura_snapshot_load(p, b.data(), b.size()), MIYURA_OK);
    miyura_destroy(p);
}

// ------------------------------------------------------------------------------------------------
TEST(sn_35_v3_round_trip_resumes_bit_identically) {
    Fast f;
    if (!f.a) return;
    CHECK(!same_state(f.a, f.b));
    const Bytes t0 = stats(f.b);
    MiyuraSnapshotLoadReport rep{};
    rep.struct_size = sizeof rep;
    CHECK_EQ(miyura_snapshot_load_ex(f.b, f.v3.data(), f.v3.size(), &rep, nullptr), MIYURA_OK);
    CHECK_EQ(rep.format, 3u);
    CHECK_EQ(rep.flags, 0u);
    CHECK_EQ(rep.reserved0, 0u);
    CHECK(stats(f.b) == t0);  // the load leaves the statistics alone
    CHECK(same_state(f.a, f.b));
    CHECK(save(f.b) == f.v3);
    Bytes ra, rb;
    run(f.a, 24, 60, &ra);
    run(f.b, 24, 60, &rb);
    CHECK(ra == rb);
    CHECK(save(f.a) == save(f.b));
    // plain load too
    CHECK_EQ(miyura_snapshot_load(f.b, f.v3.data(), f.v3.size()), MIYURA_OK);
}

// The rest-shape term of a substep reads the sheet contacts of the substep before it: with a sheet held against a moving
// collider the run resumes bit-exactly only because the snapshot carries them.
TEST(sn_35_a_sheet_in_contact_resumes_bit_identically) {
    AllKinds k;
    k.sd.flags |= MIYURA_SHEET_FLAG_REST_SHAPE;
    k.mb.colliders.push_back(default_sphere_collider(1, 0xFFFFFFFFu, -0.12f, -0.10f, 0.09f, 0.06f));
    MiyuraInstance* a = make(&k.desc(), MIYURA_RUN_MODE_FAST);
    MiyuraInstance* b = make(&k.desc(), MIYURA_RUN_MODE_FAST);
    MiyuraInstance* c = make(&k.desc(), MIYURA_RUN_MODE_FAST);
    if (!a || !b || !c) return;
    run(a, 0, 24);
    run(b, 0, 5);
    const Bytes s = save(a);
    const size_t SP = a->model.total_sheet_particles, area = 192u + a->layout.persistent_bytes;
    uint32_t hits = 0u;
    for (size_t i = 0; i < SP; ++i) hits += s[area + SP * 12u + i];
    CHECK(hits > 0u);
    CHECK_EQ(miyura_snapshot_load(b, s.data(), s.size()), MIYURA_OK);
    CHECK(save(b) == s);
    Bytes none = s;  // the same snapshot with the contacts taken out
    std::memset(none.data() + area, 0, SP * 13u);
    rehash(none);
    CHECK_EQ(miyura_snapshot_load(c, none.data(), none.size()), MIYURA_OK);
    Bytes ra, rb, rc;
    run(a, 24, 60, &ra);
    run(b, 24, 60, &rb);
    run(c, 24, 60, &rc);
    CHECK(ra == rb);
    CHECK(save(a) == save(b));
    CHECK(ra != rc);
    miyura_destroy(a);
    miyura_destroy(b);
    miyura_destroy(c);
}

// ------------------------------------------------------------------------------------------------
TEST(sn_33_steps_1_to_4) {
    Fast f;
    if (!f.a) return;
    MiyuraInstance* t = f.b;
    CHECK_EQ(miyura_snapshot_load(nullptr, f.v3.data(), f.v3.size()), MIYURA_ERR_INVALID_ARG);  // 1
    CHECK_EQ(miyura_snapshot_load(t, nullptr, f.v3.size()), MIYURA_ERR_INVALID_ARG);
    REFUSED_N(t, f.v3, 0u, MIYURA_ERR_CORRUPT_SNAPSHOT, NOF);  // 2
    REFUSED_N(t, f.v3, 15u, MIYURA_ERR_CORRUPT_SNAPSHOT, NOF);
    Bytes v = f.v3;  // 3
    std::memcpy(v.data(), "SOYOGIST", 8);
    REFUSED(t, v, MIYURA_ERR_UNSUPPORTED_VERSION, 0u);
    std::memcpy(v.data(), "MIYURASX", 8);
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, 0u);
    // 4: a v2 snapshot of the same model (from a v2-compatible instance)
    MiyuraInstance* ref = make(&f.k.desc(), MIYURA_RUN_MODE_REFERENCE);
    if (!ref) return;
    run(ref, 0, 7);
    const Bytes v2 = save(ref);
    REFUSED(t, v2, MIYURA_ERR_SNAPSHOT_MISMATCH, 8u);  // complete and recognisable: belongs elsewhere
    v = v2;
    wr32(v, 12, 3u);
    REFUSED(t, v, MIYURA_ERR_UNSUPPORTED_VERSION, 12u);
    REFUSED_N(t, v2, 95u, MIYURA_ERR_CORRUPT_SNAPSHOT, NOF);
    v = v2;
    v[100] ^= 1u;
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(v.size() - 32u));
    for (uint32_t ver : {0u, 1u, 4u, 0xFFFFFFFFu}) {
        v = f.v3;
        wr32(v, 8, ver);
        REFUSED(t, v, MIYURA_ERR_UNSUPPORTED_VERSION, 8u);
    }
    miyura_destroy(ref);
}

TEST(sn_33_steps_5_to_10) {
    Fast f;
    if (!f.a) return;
    MiyuraInstance* t = f.b;
    const size_t n = f.v3.size();
    REFUSED_N(t, f.v3, 223u, MIYURA_ERR_CORRUPT_SNAPSHOT, NOF);  // 5
    Bytes v = f.v3;
    wr32(v, 12, 191u);
    REFUSED(t, v, MIYURA_ERR_UNSUPPORTED_VERSION, 12u);
    v = f.v3;
    wr32(v, 16, 3u);
    REFUSED(t, v, MIYURA_ERR_UNSUPPORTED_VERSION, 16u);
    v = f.v3;
    wr64(v, 40, n + 8u);
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, 40u);
    v = f.v3;
    wr32(v, 60, static_cast<uint32_t>(f.contacts() + 8u));  // the parts add up to more than the total
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, 40u);
    v = f.v3;
    v.resize(n + 8u);  // a contact area of the wrong size for this model
    wr64(v, 40, n + 8u);
    rehash(v);
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, 36u);
    v = f.v3;
    wr32(v, 36, 0u);  // a contact area the header does not announce
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, 40u);
    v.erase(v.end() - 32 - static_cast<std::ptrdiff_t>(f.contacts()), v.end() - 32);  // none, for a model with sheets
    wr64(v, 40, v.size());
    rehash(v);
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, 36u);
    v = f.v3;
    wr32(v, 36, 3u);  // unknown flag
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, 36u);
    v = f.v3;  // 6
    v[192 + 40] ^= 1u;
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(n - 32u));
    v = f.v3;  // 7
    wr32(v, 32, 2u);
    rehash(v);
    REFUSED(t, v, MIYURA_ERR_UNSUPPORTED_VERSION, 32u);
    v = f.v3;  // 8
    wr32(v, 24, 2u);
    rehash(v);
    REFUSED(t, v, MIYURA_ERR_SNAPSHOT_MISMATCH, 24u);
    v = f.v3;
    wr32(v, 28, MIYURA_RUN_MODE_REFERENCE);
    rehash(v);
    REFUSED(t, v, MIYURA_ERR_SNAPSHOT_MISMATCH, 28u);
    v = f.v3;  // 9
    v[64] ^= 1u;
    rehash(v);
    REFUSED(t, v, MIYURA_ERR_SNAPSHOT_MISMATCH, 64u);
    v = f.v3;  // base bytes off by 8 with the extension area taking the difference: totals still agree
    wr64(v, 48, f.base() - 8u);
    wr32(v, 60, 8u);
    rehash(v);
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, 48u);
    v = f.v3;  // 10
    v[96] ^= 1u;
    rehash(v);
    REFUSED(t, v, MIYURA_ERR_SNAPSHOT_MISMATCH, 96u);

    // the same from real instances: another topology, another config
    AllKinds topo;
    topo.mb.add_hanging_chain(2, 0.05f, 0);
    MiyuraInstance* ta = make(&topo.desc(), MIYURA_RUN_MODE_FAST);
    AllKinds conf;
    conf.sd.xpbd_iterations = 6u;  // C class
    MiyuraInstance* ca = make(&conf.desc(), MIYURA_RUN_MODE_FAST);
    if (!ta || !ca) return;
    run(ta, 0, 3);
    run(ca, 0, 3);
    REFUSED(t, save(ta), MIYURA_ERR_SNAPSHOT_MISMATCH, 64u);
    REFUSED(t, save(ca), MIYURA_ERR_SNAPSHOT_MISMATCH, 96u);
    miyura_destroy(ta);
    miyura_destroy(ca);
}

// Extension area: an entry added to a v3 snapshot without entries (header counts fixed up, trailer rehashed).
Bytes with_entry(const Bytes& v3, size_t base, uint32_t id, uint32_t ver, uint32_t cls, uint32_t flags,
                 uint64_t state_bytes, size_t body, uint8_t pad_byte, uint32_t count) {
    const size_t x = 192u + base;
    Bytes v(v3);
    v.insert(v.begin() + static_cast<std::ptrdiff_t>(x), 24u + body, uint8_t{0u});
    wr32(v, x + 0u, id);
    wr32(v, x + 4u, ver);
    wr32(v, x + 8u, cls);
    wr32(v, x + 12u, flags);
    wr64(v, x + 16u, state_bytes);
    if (body > 0u && pad_byte) v[x + 24u + body - 1u] = pad_byte;
    wr64(v, 40, v.size());
    wr32(v, 56, count);
    wr32(v, 60, static_cast<uint32_t>(24u + body));
    rehash(v);
    return v;
}

TEST(sn_33_step_11_extension_area) {
    Fast f;
    if (!f.a) return;
    MiyuraInstance* t = f.b;
    const size_t B = f.base(), x = 192u + B;
    // (a) structure
    REFUSED(t, with_entry(f.v3, B, 1001u, 1u, 0u, 1u, 0u, 0u, 0u, 1u), MIYURA_ERR_CORRUPT_SNAPSHOT,
            static_cast<uint32_t>(x));  // entry flags
    REFUSED(t, with_entry(f.v3, B, 1001u, 1u, 2u, 0u, 64u, 8u, 0u, 1u), MIYURA_ERR_CORRUPT_SNAPSHOT,
            static_cast<uint32_t>(x));  // state bytes past the area
    REFUSED(t, with_entry(f.v3, B, 1001u, 1u, 2u, 0u, 5u, 8u, 0x7u, 1u), MIYURA_ERR_CORRUPT_SNAPSHOT,
            static_cast<uint32_t>(x));  // non-zero padding
    REFUSED(t, with_entry(f.v3, B, 1001u, 1u, 0u, 0u, 0u, 0u, 0u, 2u), MIYURA_ERR_CORRUPT_SNAPSHOT, 56u);  // count
    {
        Bytes v = with_entry(f.v3, B, 1001u, 1u, 0u, 0u, 0u, 4u, 0u, 1u);  // 4 bytes left over: not a whole entry
        REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(x + 24u));
    }
    Bytes v = f.v3;  // count without entries
    wr32(v, 56, 1u);
    rehash(v);
    REFUSED(t, v, MIYURA_ERR_CORRUPT_SNAPSHOT, 56u);
    // (b) identity: a well-formed entry the instance did not select
    REFUSED(t, with_entry(f.v3, B, 1001u, 1u, 0u, 0u, 0u, 0u, 0u, 1u), MIYURA_ERR_SNAPSHOT_MISMATCH, 56u);
    REFUSED(t, with_entry(f.v3, B, 1001u, 1u, 2u, 0u, 5u, 8u, 0u, 1u), MIYURA_ERR_SNAPSHOT_MISMATCH, 56u);
    // the structure pass runs before the identity pass even when the identity would also fail
    REFUSED(t, with_entry(f.v3, B, 1001u, 1u, 2u, 0u, 5u, 8u, 0x7u, 1u), MIYURA_ERR_CORRUPT_SNAPSHOT,
            static_cast<uint32_t>(x));
}

TEST(sn_33_step_12_and_sn_22) {
    Fast f;
    if (!f.a) return;
    MiyuraInstance* t = f.b;
    miyura::BaseField fl[miyura::kBaseFieldMax];
    const uint32_t nf = miyura::base_state_fields(f.a->model, f.a->layout, fl);
    CHECK_EQ(nf, 17u);
    auto at = [&](uint32_t region) { return 192u + fl[region - 1u].offset; };
    auto poke = [&](size_t off, uint8_t val) {
        Bytes v = f.v3;
        v[off] = val;
        rehash(v);
        return v;
    };
    auto poke32 = [&](size_t off, uint32_t val) {
        Bytes v = f.v3;
        wr32(v, off, val);
        rehash(v);
        return v;
    };
    // item 1 (v2 and v3)
    const uint32_t hdr = static_cast<uint32_t>(at(1));
    REFUSED(t, poke32(at(1) + 8u, 0xBF800000u), MIYURA_ERR_CORRUPT_SNAPSHOT, hdr);  // negative accumulator
    REFUSED(t, poke32(at(1) + 12u, 0x7F800000u), MIYURA_ERR_CORRUPT_SNAPSHOT, hdr);
    REFUSED(t, poke32(at(1) + 16u, 2u), MIYURA_ERR_CORRUPT_SNAPSHOT, hdr);
    REFUSED(t, poke32(at(1) + 20u, 1u), MIYURA_ERR_CORRUPT_SNAPSHOT, hdr);
    for (uint32_t r : {2u, 3u, 4u, 5u, 6u, 8u, 10u, 11u, 12u, 14u, 15u, 16u}) {
        if (fl[r - 1u].count == 0u) continue;
        REFUSED(t, poke32(at(r) + 4u, 0x7FC00000u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(at(r)));
    }
    // item 2 (v3 only)
    REFUSED(t, poke(at(7), 0x02u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(at(7)));
    REFUSED(t, poke(at(7) + 1u, 0x80u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(at(7)));
    REFUSED(t, poke(at(9), 0x02u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(at(9)));
    REFUSED(t, poke(at(13) + 1u, 0x03u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(at(13)));
    for (uint8_t bit : {uint8_t{0x01u}, uint8_t{0x02u}, uint8_t{0x10u}, uint8_t{0x80u}})
        REFUSED(t, poke(at(17), bit), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(at(17)));
    // padding: between header (24 bytes) and field 2 (align 16), and the tail to 64
    const size_t pad_after_hdr = at(1) + 24u;
    CHECK(pad_after_hdr < at(2));
    REFUSED(t, poke(pad_after_hdr, 0x01u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(pad_after_hdr));
    const size_t end17 = at(17) + fl[16].count;
    if (end17 < 192u + f.base()) {
        REFUSED(t, poke(192u + f.base() - 1u, 0x01u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(end17));
    }
    // sheet contact area: finite normals, hit bytes 0 or 1, zero padding
    const size_t area = 192u + f.base(), hit = area + f.a->model.total_sheet_particles * 12u;
    CHECK(hit + f.a->model.total_sheet_particles < area + f.contacts());  // this model has padding to test
    REFUSED(t, poke32(area + 4u, 0x7F800000u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(area));
    REFUSED(t, poke(hit + 1u, 0x02u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(hit));
    REFUSED(t, poke(area + f.contacts() - 1u, 0x01u), MIYURA_ERR_CORRUPT_SNAPSHOT, static_cast<uint32_t>(hit));
    CHECK_EQ(miyura_snapshot_load(t, poke(hit + 1u, 0x01u).data(), f.v3.size()), MIYURA_OK);
    // accepted values: -1 / 0 / 1 side signs, 0 / 1 flags, contact bits 2 and 3
    for (uint8_t ok : {uint8_t{0x00u}, uint8_t{0x01u}, uint8_t{0xFFu}}) CHECK_EQ(miyura_snapshot_load(t, poke(at(7), ok).data(), f.v3.size()), MIYURA_OK);
    for (uint8_t ok : {uint8_t{0x00u}, uint8_t{0x04u}, uint8_t{0x08u}, uint8_t{0x0Cu}})
        CHECK_EQ(miyura_snapshot_load(t, poke(at(17), ok).data(), f.v3.size()), MIYURA_OK);

    // the v2 load keeps the 2.0 checks, so the same bytes in a v2 snapshot are accepted
    MiyuraInstance* ref = make(&f.k.desc(), MIYURA_RUN_MODE_REFERENCE);
    if (!ref) return;
    run(ref, 0, 8);
    Bytes v2 = save(ref);
    const size_t o7 = 64u + fl[6].offset, o17 = 64u + fl[16].offset, opad = 64u + fl[0].offset + 24u;
    for (size_t off : {o7, o17, opad}) {
        Bytes v = v2;
        v[off] = 0x02u;
        rehash(v);
        CHECK_EQ(miyura_snapshot_load(ref, v.data(), v.size()), MIYURA_OK);
    }
    miyura_destroy(ref);
}

// ------------------------------------------------------------------------------------------------
TEST(sn_34_load_ex_arguments) {
    Fast f;
    if (!f.a) return;
    MiyuraErrorInfo e;
    MiyuraSnapshotLoadReport rep{};
    auto reset_e = [&] {
        std::memset(&e, 0xCD, sizeof e);
        e.struct_size = sizeof e;
    };
    reset_e();
    rep.struct_size = sizeof rep;
    CHECK_EQ(miyura_snapshot_load_ex(nullptr, f.v3.data(), f.v3.size(), &rep, &e), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(e.stage, MIYURA_STAGE_ARGUMENT);
    reset_e();
    CHECK_EQ(miyura_snapshot_load_ex(f.b, nullptr, 0, &rep, &e), MIYURA_ERR_INVALID_ARG);
    CHECK_EQ(e.stage, MIYURA_STAGE_ARGUMENT);
    reset_e();
    rep.struct_size = 12u;
    CHECK_EQ(miyura_snapshot_load_ex(f.b, f.v3.data(), f.v3.size(), &rep, &e), MIYURA_ERR_STRUCT_SIZE);
    CHECK_EQ(e.stage, MIYURA_STAGE_STRUCT_SIZE);
    CHECK_EQ(e.field_offset, 0u);
    CHECK(!same_state(f.a, f.b));
    // report size checked before the snapshot itself
    reset_e();
    CHECK_EQ(miyura_snapshot_load_ex(f.b, f.v3.data(), 3u, &rep, &e), MIYURA_ERR_STRUCT_SIZE);
    // frozen handle: family before the report size
    MiyuraCreateInfo ci{};
    ci.struct_size = sizeof ci;
    ci.profile_version = MIYURA_PROFILE_VERSION_1;
    ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
    ci.legacy_config = v1_fixture_config(1u, MIYURA_RUN_MODE_REFERENCE);
    ci.legacy_config_size = sizeof(MiyuraV1InstanceConfig);
    MiyuraInstance* fz = nullptr;
    CHECK_EQ(miyura_create_ex(&ci, &fz, nullptr), MIYURA_OK);
    if (fz) {
        reset_e();
        CHECK_EQ(miyura_snapshot_load_ex(fz, f.v3.data(), f.v3.size(), &rep, &e), MIYURA_ERR_WRONG_PROFILE_FAMILY);
        CHECK_EQ(e.stage, MIYURA_STAGE_IDENTITY);
        CHECK_EQ(miyura_snapshot_load_ex(fz, nullptr, 0, &rep, &e), MIYURA_ERR_INVALID_ARG);
        miyura_destroy(fz);
    }
    // report and err may be NULL
    CHECK_EQ(miyura_snapshot_load_ex(f.b, f.v3.data(), f.v3.size(), nullptr, nullptr), MIYURA_OK);
    CHECK(same_state(f.a, f.b));
    // a v2-compatible instance reports format 2
    MiyuraInstance* ref = make(&f.k.desc(), MIYURA_RUN_MODE_REFERENCE);
    if (!ref) return;
    run(ref, 0, 4);
    const Bytes v2 = save(ref);
    rep.struct_size = sizeof rep;
    rep.format = 99u;
    CHECK_EQ(miyura_snapshot_load_ex(ref, v2.data(), v2.size(), &rep, nullptr), MIYURA_OK);
    CHECK_EQ(rep.format, 2u);
    CHECK_EQ(rep.flags, 0u);
    // and refuses v3 at step 4
    reset_e();
    CHECK_EQ(miyura_snapshot_load_ex(ref, f.v3.data(), f.v3.size(), &rep, &e), MIYURA_ERR_UNSUPPORTED_VERSION);
    CHECK_EQ(e.stage, MIYURA_STAGE_SNAPSHOT);
    CHECK_EQ(e.field_offset, 8u);
    miyura_destroy(ref);
}

// ------------------------------------------------------------------------------------------------
TEST(sn_6_5_hot_parameters_between_fast_instances) {
    AllKinds p1, p2;
    p2.mb.chains[0].stiffness_rate *= 0.5f;  // P class
    p2.sd.damping_rate = 3.0f;               // P class
    MiyuraInstance* a = make(&p1.desc(), MIYURA_RUN_MODE_FAST);
    MiyuraInstance* b = make(&p2.desc(), MIYURA_RUN_MODE_FAST);
    MiyuraInstance* c = make(&p2.desc(), MIYURA_RUN_MODE_FAST);
    if (!a || !b || !c) return;
    MiyuraDigestSet da{}, db{};
    da.struct_size = db.struct_size = sizeof da;
    CHECK_EQ(miyura_query_digests(a, &da), MIYURA_OK);
    CHECK_EQ(miyura_query_digests(b, &db), MIYURA_OK);
    CHECK(std::memcmp(da.topology, db.topology, 32) == 0);
    CHECK(std::memcmp(da.config, db.config, 32) == 0);
    CHECK(std::memcmp(da.params, db.params, 32) != 0);
    run(a, 0, 20);
    const Bytes s = save(a);
    MiyuraSnapshotLoadReport rep{};
    rep.struct_size = sizeof rep;
    CHECK_EQ(miyura_snapshot_load_ex(b, s.data(), s.size(), &rep, nullptr), MIYURA_OK);
    CHECK_EQ(rep.format, 3u);
    CHECK_EQ(rep.flags, MIYURA_LOAD_REPORT_PARAMS_DIFFER);
    CHECK(same_state(a, b));  // state taken over, parameters not compared
    // b keeps its own parameters: its digests are unchanged and it now writes its own params digest
    MiyuraDigestSet db2{};
    db2.struct_size = sizeof db2;
    CHECK_EQ(miyura_query_digests(b, &db2), MIYURA_OK);
    CHECK(std::memcmp(&db, &db2, sizeof db) == 0);
    const Bytes sb = save(b);
    CHECK(std::memcmp(sb.data() + 128, db.params, 32) == 0);
    CHECK(std::memcmp(sb.data() + 192, s.data() + 192, a->layout.persistent_bytes) == 0);
    // continuing: b equals any P2 instance resumed from the same state, and differs from a (other parameters)
    CHECK_EQ(miyura_snapshot_load(c, s.data(), s.size()), MIYURA_OK);
    Bytes ra, rb, rc;
    run(a, 20, 40, &ra);
    run(b, 20, 40, &rb);
    run(c, 20, 40, &rc);
    CHECK(rb == rc);
    CHECK(ra != rb);
    // back the other way: a takes b's v3 and reports the difference too
    rep.flags = 0u;
    CHECK_EQ(miyura_snapshot_load_ex(a, save(b).data(), sb.size(), &rep, nullptr), MIYURA_OK);
    CHECK_EQ(rep.flags, MIYURA_LOAD_REPORT_PARAMS_DIFFER);
    miyura_destroy(a);
    miyura_destroy(b);
    miyura_destroy(c);
}

// ------------------------------------------------------------------------------------------------ matrix
namespace {

struct Frozen {
    MiyuraInstance* p = nullptr;
    uint32_t profile;
    explicit Frozen(uint32_t prof) : profile(prof) {
        MiyuraCreateInfo ci{};
        ci.struct_size = sizeof ci;
        ci.profile_version = prof;
        ci.run_mode = MIYURA_RUN_MODE_REFERENCE;
        ci.legacy_config = v1_fixture_config(prof, MIYURA_RUN_MODE_REFERENCE);
        ci.legacy_config_size = sizeof(MiyuraV1InstanceConfig);
        CHECK_EQ(miyura_create_ex(&ci, &p, nullptr), MIYURA_OK);
    }
    ~Frozen() {
        if (p) miyura_destroy(p);
    }
    void steps(uint64_t from, uint64_t to, std::vector<uint8_t>* rec) {
        for (uint64_t i = from + 1u; i <= to; ++i) {  // 1.x frame indices start at 1
            std::vector<uint8_t> o;
            CHECK_EQ(v1_fixture_step(p, profile, MIYURA_RUN_MODE_REFERENCE, i, &o), MIYURA_V1_OK);
            if (rec) rec->insert(rec->end(), o.begin(), o.end());
        }
    }
    Bytes save1() const {
        uint32_t n = 0;
        CHECK_EQ(miyura_v1_query_state_size(p, &n), MIYURA_V1_OK);
        Bytes b(n);
        CHECK_EQ(miyura_v1_save_state(p, b.data(), n), MIYURA_V1_OK);
        return b;
    }
};

// "Refused by the 1.x rules": a non-OK 1.x status through the v1 family, the frozen state unchanged, and the 2.x
// snapshot entry refusing the frozen handle.
void frozen_refuses(Frozen& t, const Bytes& buf, int line) {
    const Bytes before = t.save1();
    const MiyuraV1Status st = miyura_v1_load_state(t.p, buf.data(), static_cast<uint32_t>(buf.size()));
    ++tfw::checks();
    if (st == MIYURA_V1_OK) tfw::report_fail(__FILE__, line, "frozen handle accepted a foreign snapshot");
    ++tfw::checks();
    if (t.save1() != before) tfw::report_fail(__FILE__, line, "frozen state changed");
    ++tfw::checks();
    if (miyura_snapshot_load(t.p, buf.data(), buf.size()) != MIYURA_ERR_WRONG_PROFILE_FAMILY)
        tfw::report_fail(__FILE__, line, "2.x load on a frozen handle");
}

void p3_refuses(MiyuraInstance* t, const Bytes& buf, MiyuraStatus st, int line) {
    const Bytes before = save(t);
    const MiyuraStatus got = miyura_snapshot_load(t, buf.data(), buf.size());
    ++tfw::checks();
    if (got != st) tfw::report_fail(__FILE__, line, "got " + std::to_string(got) + " want " + std::to_string(st));
    ++tfw::checks();
    if (save(t) != before) tfw::report_fail(__FILE__, line, "profile-3 state changed");
}

}  // namespace

TEST(sn_40_matrix) {
    Frozen f1(1u), f2(2u);
    AllKinds k;
    MiyuraInstance* v2c = make(&k.desc(), MIYURA_RUN_MODE_REFERENCE);
    MiyuraInstance* fast = make(&k.desc(), MIYURA_RUN_MODE_FAST);
    if (!f1.p || !f2.p || !v2c || !fast) return;
    f1.steps(0, 10, nullptr);
    f2.steps(0, 10, nullptr);
    run(v2c, 0, 10);
    run(fast, 0, 10);

    // sources
    Frozen w1(1u), w2(2u);
    w1.steps(0, 30, nullptr);
    w2.steps(0, 30, nullptr);
    const Bytes soy1 = w1.save1(), soy2 = w2.save1();
    CHECK(std::memcmp(soy1.data(), "SOYOGIST", 8) == 0);
    MiyuraInstance* wref = make(&k.desc(), MIYURA_RUN_MODE_REFERENCE);
    MiyuraInstance* wfast = make(&k.desc(), MIYURA_RUN_MODE_FAST);
    if (!wref || !wfast) return;
    run(wref, 0, 30);
    run(wfast, 0, 30);
    const Bytes v2 = save(wref), v3fast = save(wfast);
    Bytes v2minor = v2;  // same length, minor 1
    wr32(v2minor, 16, 1u);
    rehash(v2minor);
    Bytes v2minor_len = v2minor;  // another length
    v2minor_len.resize(v2minor_len.size() + 16u);
    rehash(v2minor_len);
    // v3 REFERENCE with a non-empty extension selection (synthesised)
    Bytes v3ref = with_entry(v3fast, wfast->layout.persistent_bytes, 1001u, 1u, 0u, 0u, 0u, 0u, 0u, 1u);
    wr32(v3ref, 28, MIYURA_RUN_MODE_REFERENCE);
    rehash(v3ref);
    Bytes broken = v2;
    broken.resize(broken.size() / 2u);
    Bytes broken3 = v3fast;
    broken3.resize(broken3.size() / 2u);

    // row 1: SOYOGIST profile 1
    {
        Frozen r(1u);  // accepted by a profile-1 frozen instance and resumes in lockstep with the writer
        CHECK_EQ(miyura_v1_load_state(r.p, soy1.data(), static_cast<uint32_t>(soy1.size())), MIYURA_V1_OK);
        std::vector<uint8_t> ow, orr;
        w1.steps(30, 50, &ow);
        r.steps(30, 50, &orr);
        CHECK(ow == orr);
    }
    frozen_refuses(f2, soy1, __LINE__);
    p3_refuses(v2c, soy1, MIYURA_ERR_UNSUPPORTED_VERSION, __LINE__);
    p3_refuses(fast, soy1, MIYURA_ERR_UNSUPPORTED_VERSION, __LINE__);
    // row 2: SOYOGIST profile 2
    frozen_refuses(f1, soy2, __LINE__);
    {
        Frozen r(2u);
        CHECK_EQ(miyura_v1_load_state(r.p, soy2.data(), static_cast<uint32_t>(soy2.size())), MIYURA_V1_OK);
        std::vector<uint8_t> ow, orr;
        w2.steps(30, 50, &ow);
        r.steps(30, 50, &orr);
        CHECK(ow == orr);
    }
    p3_refuses(v2c, soy2, MIYURA_ERR_UNSUPPORTED_VERSION, __LINE__);
    p3_refuses(fast, soy2, MIYURA_ERR_UNSUPPORTED_VERSION, __LINE__);
    // row 3: MIYURAST v2, minor 0
    frozen_refuses(f1, v2, __LINE__);
    frozen_refuses(f2, v2, __LINE__);
    CHECK_EQ(miyura_snapshot_load(v2c, v2.data(), v2.size()), MIYURA_OK);  // same model, same parameters
    {
        Bytes rw, rv;
        run(wref, 30, 50, &rw);
        run(v2c, 30, 50, &rv);
        CHECK(rw == rv);
    }
    p3_refuses(fast, v2, MIYURA_ERR_SNAPSHOT_MISMATCH, __LINE__);
    // row 4: MIYURAST v2, minor not 0
    frozen_refuses(f1, v2minor, __LINE__);
    frozen_refuses(f2, v2minor, __LINE__);
    p3_refuses(v2c, v2minor, MIYURA_ERR_UNSUPPORTED_VERSION, __LINE__);
    p3_refuses(v2c, v2minor_len, MIYURA_ERR_CORRUPT_SNAPSHOT, __LINE__);
    p3_refuses(fast, v2minor, MIYURA_ERR_SNAPSHOT_MISMATCH, __LINE__);
    // row 5: v3 REFERENCE with extensions
    frozen_refuses(f1, v3ref, __LINE__);
    frozen_refuses(f2, v3ref, __LINE__);
    p3_refuses(v2c, v3ref, MIYURA_ERR_UNSUPPORTED_VERSION, __LINE__);
    p3_refuses(fast, v3ref, MIYURA_ERR_SNAPSHOT_MISMATCH, __LINE__);
    // row 6: v3 FAST
    frozen_refuses(f1, v3fast, __LINE__);
    frozen_refuses(f2, v3fast, __LINE__);
    p3_refuses(v2c, v3fast, MIYURA_ERR_UNSUPPORTED_VERSION, __LINE__);
    CHECK_EQ(miyura_snapshot_load(fast, v3fast.data(), v3fast.size()), MIYURA_OK);
    {
        Bytes rw, rv;
        run(wfast, 30, 50, &rw);
        run(fast, 30, 50, &rv);
        CHECK(rw == rv);
    }
    // row 7: damaged or truncated
    for (const Bytes* b : {&broken, &broken3}) {
        frozen_refuses(f1, *b, __LINE__);
        frozen_refuses(f2, *b, __LINE__);
        p3_refuses(fast, *b, MIYURA_ERR_CORRUPT_SNAPSHOT, __LINE__);
    }
    p3_refuses(v2c, broken, MIYURA_ERR_CORRUPT_SNAPSHOT, __LINE__);
    p3_refuses(v2c, broken3, MIYURA_ERR_UNSUPPORTED_VERSION, __LINE__);  // step 4 sees version 3 first
    {
        Bytes d = v3fast;
        d[200] ^= 1u;
        p3_refuses(fast, d, MIYURA_ERR_CORRUPT_SNAPSHOT, __LINE__);
        Bytes d2 = v2;
        d2[200] ^= 1u;
        p3_refuses(v2c, d2, MIYURA_ERR_CORRUPT_SNAPSHOT, __LINE__);
    }
    miyura_destroy(v2c);
    miyura_destroy(fast);
    miyura_destroy(wref);
    miyura_destroy(wfast);
}

// ------------------------------------------------------------------------------------------------
namespace {

std::string v3_line() {
    AllKinds k;
    MiyuraInstance* p = make(&k.desc(), MIYURA_RUN_MODE_FAST);
    if (!p) return "";
    run(p, 0, 45);
    const Bytes b = save(p);
    miyura_destroy(p);
    uint8_t d[32];
    miyura::sha256(b.data(), b.size(), d);
    static const char* hx = "0123456789abcdef";
    std::string s = "all_kinds_fast_f45 " + std::to_string(b.size()) + " ";
    for (uint8_t x : d) {
        s.push_back(hx[x >> 4]);
        s.push_back(hx[x & 15]);
    }
    return s;
}

}  // namespace

TEST(sn_6_6_v3_bytes_fixed_across_builds) {
    const std::string got = v3_line();
    std::ifstream in(std::string(MIYURA_TEST_DATA_DIR) + "/snapshot_v3/manifest.txt");
    std::string line, want;
    while (std::getline(in, line))
        if (line.rfind("all_kinds_fast_f45 ", 0) == 0) want = line;
    CHECK(!want.empty());
    CHECK(got == want);
    if (got != want) std::printf("  got  %s\n  want %s\n", got.c_str(), want.c_str());
}

int main(int argc, char** argv) {
    if (argc > 1 && std::strcmp(argv[1], "--emit") == 0) {
        std::printf("%s\n", v3_line().c_str());
        return 0;
    }
    return tfw::run_all(argc, argv);
}
