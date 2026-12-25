// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#if defined(MIYURA_ENABLE_TEST_FIXTURES)

#include <cstring>

#include "runtime/myr_ext_registry.h"
#include "runtime/myr_ext_run.h"
#include "runtime/myr_ext_test.h"
#include "state/myr_instance.h"

namespace miyura {

namespace {

using namespace xtest;

thread_local RecSink g_rec = nullptr;
thread_local void* g_rec_user = nullptr;
thread_local ScrSink g_scr = nullptr;
thread_local void* g_scr_user = nullptr;

inline uint32_t w32(const uint8_t* b, uint32_t off) {
    uint32_t v;
    std::memcpy(&v, b + off, 4u);
    return v;
}
inline float f32(const uint8_t* b, uint32_t off) {
    float v;
    std::memcpy(&v, b + off, 4u);
    return v;
}
inline void put32(uint8_t* b, uint32_t off, uint32_t v) { std::memcpy(b + off, &v, 4u); }
inline void putf(uint8_t* b, uint32_t off, float v) { std::memcpy(b + off, &v, 4u); }
inline float qnan() {
    const uint32_t bits = 0x7FC00000u;
    float f;
    std::memcpy(&f, &bits, 4u);
    return f;
}

MiyuraStatus fail(ErrDetail* e, MiyuraStatus st, uint32_t off) {
    return efail(e, st, MIYURA_STAGE_EXTENSION, off);
}

const uint32_t kDef4[1] = {4u};
const uint32_t kDefMove0[4] = {16u, 0u, 0x00000000u, 0u};  // dy = 0
const uint32_t kDefMove1[4] = {16u, 0u, 0x3F800000u, 0u};  // k = 1
const uint32_t kDefHist[4] = {16u, 0u, 0x3F800000u, 0u};   // gain = 1
const uint32_t kDefVCA[4] = {16u, 0u, 0u, 0u};

// ---- parameter and frame block checks  ----
MiyuraStatus chk_move(const Model&, const uint8_t* b, uint32_t n, ErrDetail* e) {
    if (n != 16u) return fail(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    if (w32(b, 4u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 4u);
    if (w32(b, 12u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 12u);
    if (!is_finite_f32(f32(b, 8u))) return fail(e, MIYURA_ERR_NON_FINITE_INPUT, 8u);
    return MIYURA_OK;
}
MiyuraStatus chk_hist(const Model&, const uint8_t* b, uint32_t n, ErrDetail* e) {
    if (n != 16u) return fail(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    if (w32(b, 12u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 12u);
    if (!is_finite_f32(f32(b, 8u))) return fail(e, MIYURA_ERR_NON_FINITE_INPUT, 8u);
    return MIYURA_OK;
}
MiyuraStatus chk_vca(const Model&, const uint8_t* b, uint32_t n, ErrDetail* e) {
    if (n != 16u) return fail(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    if (w32(b, 4u) > 1u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 4u);
    if (w32(b, 8u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 8u);
    if (w32(b, 12u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 12u);
    return MIYURA_OK;
}
MiyuraStatus chk_badp(const Model&, const uint8_t* b, uint32_t n, ErrDetail* e) {
    if (n != 12u) return fail(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    if (w32(b, 4u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 4u);
    if (!is_finite_f32(f32(b, 8u))) return fail(e, MIYURA_ERR_NON_FINITE_INPUT, 8u);
    return MIYURA_OK;
}
MiyuraStatus blk_blk(const Model&, const uint8_t* b, uint32_t n, ErrDetail* e) {
    if (n != 16u) return fail(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    if (w32(b, 4u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 4u);
    if (w32(b, 12u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 12u);
    if (!is_finite_f32(f32(b, 8u))) return fail(e, MIYURA_ERR_NON_FINITE_INPUT, 8u);
    return MIYURA_OK;
}
MiyuraStatus blk_vfj(const Model& m, const uint8_t* b, uint32_t n, ErrDetail* e) {
    if (n != 16u) return fail(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    const uint32_t action = w32(b, 4u), target = w32(b, 8u);
    if (action > 5u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 4u);
    const uint32_t limit[6] = {m.root_slot_count, m.chain_count, m.chain_count,
                               m.collider_count,  m.sheet_count, m.sheet_count};
    if (target >= limit[action]) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 8u);
    if (w32(b, 12u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 12u);
    return MIYURA_OK;
}
MiyuraStatus blk_vnan(const Model&, const uint8_t* b, uint32_t n, ErrDetail* e) {
    if (n != 8u) return fail(e, MIYURA_ERR_STRUCT_SIZE, 0u);
    if (w32(b, 4u) != 0u) return fail(e, MIYURA_ERR_VALIDATION_FAILED, 4u);
    return MIYURA_OK;
}

// ---- hooks ----
void h_noop(const ExtCall&) {}

void rec(uint32_t id, const ExtCall& c) {
    if (!g_rec) return;
    RecEntry r{};
    r.id = id;
    r.hook = c.hook;
    r.object = c.object;
    r.node = c.node;
    r.substep = c.substep;
    r.warmup = c.warmup ? 1u : 0u;
    r.first_half = c.warmup_first_half ? 1u : 0u;
    g_rec(g_rec_user, r);
}

void h_rec(const ExtCall& c) { rec(kRec, c); }

// MOVE-*: every free node of the chain (CP) or of every chain (BX1).
template <int Kind>
void h_move(const ExtCall& c) {
    rec(c.slot->d->id, c);
    const float a = f32(c.rt->param_ptr(*c.slot), 8u);
    const Model& m = *c.m;
    const uint32_t c0 = c.object == kNoObject ? 0u : c.object;
    const uint32_t c1 = c.object == kNoObject ? m.chain_count : c.object + 1u;
    for (uint32_t ch = c0; ch < c1; ++ch) {
        const uint32_t b = m.chains[ch].first_node;
        for (uint32_t i = 1u; i < m.chains[ch].node_count; ++i) {
            if (!ext_node_free(m, ch, i)) continue;
            V3& p = c.S->p[b + i];
            if constexpr (Kind == 0) p.y = p.y + a;       // MOVE-A, MOVE-D
            else if constexpr (Kind == 1) p.y = p.y * a;  // MOVE-B
            else p.z = p.z + a;                           // MOVE-C
        }
    }
}

// HIST: state {fc_count, reserved0, probe, reserved1}; params {16, nan_at_fc, gain, reserved}.
uint32_t st_hist_bytes(const Model&, const uint8_t*) { return 16u; }
uint32_t st_hist_check(const uint8_t*, const uint8_t* st, uint32_t) {
    if (w32(st, 4u) != 0u) return 4u;
    if (!is_finite_f32(f32(st, 8u))) return 8u;
    if (w32(st, 12u) != 0u) return 12u;
    return kNoObject;
}
bool st_hist_finite(const uint8_t* st, uint32_t) { return is_finite_f32(f32(st, 8u)); }
void h_hist(const ExtCall& c) {
    uint8_t* st = c.rt->state_ptr(*c.slot);
    const uint8_t* pr = c.rt->param_ptr(*c.slot);
    if (c.hook == kHookSE) {
        const Model& m = *c.m;
        if (m.chain_count > 0u && m.chains[0].node_count > 1u) {
            putf(st, 8u, f32(pr, 8u) * c.S->p[m.chains[0].first_node + 1u].y);
        }
    } else {  // FC
        const uint32_t n = w32(st, 0u) + 1u;
        put32(st, 0u, n);
        const uint32_t nan_at = w32(pr, 4u);
        if (nan_at != 0u && n == nan_at) putf(st, 8u, qnan());
    }
}

// SCR: scratch {tag, acc}.
uint32_t st_scr_bytes(const Model&, const uint8_t*) { return 8u; }
void h_scr(const ExtCall& c) {
    uint8_t* st = c.rt->state_ptr(*c.slot);
    if (c.hook == kHookSB) {
        if (c.first_sb && g_scr) g_scr(g_scr_user, w32(st, 0u) == 0u && w32(st, 4u) == 0u);
        put32(st, 0u, w32(st, 0u) + 1u);
    } else {
        putf(st, 4u, f32(st, 4u) + 1.0f);
    }
}

void h_blk(const ExtCall& c) {
    if (!c.slot->block) return;
    const Model& m = *c.m;
    if (!ext_node_free(m, c.object, 1u)) return;
    V3& p = c.S->p[m.chains[c.object].first_node + 1u];
    p.y = p.y + f32(c.slot->block, 8u);
}

void h_vca(const ExtCall& c) {
    if (w32(c.rt->param_ptr(*c.slot), 4u) == 0u) {
        *c.alpha_lin = 1.0f;
        *c.alpha_ang = 1.0f;
    } else {
        *c.take_carry = true;
    }
}

void h_vcv(const ExtCall& c) {
    if (c.node + 1u != c.m->chains[c.object].node_count) return;
    *c.v = V3{2.0f * c.v_cap, 0.0f, 0.0f};
}

void h_vhitc(const ExtCall& c) {
    const uint32_t last = c.m->chains[c.object].node_count - 1u;
    if (ext_node_free(*c.m, c.object, last)) ext_add_hit(*c.contacts, last, V3{0.0f, 1.0f, 0.0f}, 0.0f);
}

void h_vhitb(const ExtCall& c) {
    for (uint32_t ch = 0; ch < c.m->chain_count; ++ch) {
        const uint32_t last = c.m->chains[ch].node_count - 1u;
        if (ext_node_free(*c.m, ch, last)) ext_add_hit(c.contacts[ch], last, V3{0.0f, 1.0f, 0.0f}, 0.0f);
    }
}

void h_vfj(const ExtCall& c) {
    if (!c.slot->block) return;
    const uint32_t action = w32(c.slot->block, 4u), target = w32(c.slot->block, 8u);
    switch (action) {
        case 0u: ext_truncate_root(c, target); break;
        case 1u: ext_rigid_carry_chain(c, target); break;
        case 2u: ext_rehome_chain(c, target); break;
        case 3u: ext_truncate_collider(c, target); break;
        case 4u: ext_rigid_carry_sheet(c, target); break;
        default: ext_rehome_sheet(c, target); break;
    }
}

void h_vnan(const ExtCall& c) {
    if (!c.slot->block || c.object != 0u || !ext_node_free(*c.m, 0u, 1u)) return;
    c.S->p[c.m->chains[0].first_node + 1u].x = qnan();
}

// ---- the fixture table (ascending id, all version 1) ----
constexpr uint32_t P3 = 1u << MIYURA_PROFILE_VERSION_3;
constexpr uint32_t kAllHooks = (1u << kHookCount) - 1u;

ExtDesc make(uint32_t id, uint32_t hooks, void (*hook)(const ExtCall&), const uint32_t* def = kDef4,
             const char* wc = "T") {
    ExtDesc d;
    d.id = id;
    d.version = 1u;
    d.profile_mask = P3;
    d.flags = kExtTestFixture;
    d.hooks = hooks;
    d.default_params = def;
    d.word_class = wc;
    d.hook = hook;
    return d;
}

struct Table {
    ExtDesc e[64];
    uint32_t n = 0u;
    Table() {
        for (uint32_t h = 0; h < kHookCount; ++h) e[n++] = make(kE0 + h, 1u << h, h_noop);
        e[n++] = make(kRec, kAllHooks, h_rec);
        const uint32_t cp_bx1 = hook_bit(kHookCP) | hook_bit(kHookBX1);
        ExtDesc d = make(kMoveA, cp_bx1, h_move<0>, kDefMove0, "TTPT");
        d.check_params = chk_move;
        e[n++] = d;
        d = make(kMoveB, cp_bx1, h_move<1>, kDefMove1, "TTPT");
        d.check_params = chk_move;
        e[n++] = d;
        d = make(kMoveC, cp_bx1, h_move<2>, kDefMove0, "TTPT");
        d.check_params = chk_move;
        e[n++] = d;
        d = make(kMoveD, hook_bit(kHookCP), h_move<0>, kDefMove0, "TTPT");
        d.check_params = chk_move;
        e[n++] = d;
        d = make(kHist, hook_bit(kHookSE) | hook_bit(kHookFC), h_hist, kDefHist, "TCPT");
        d.state_class = MIYURA_EXT_STATE_HISTORY;
        d.check_params = chk_hist;
        d.state_bytes = st_hist_bytes;
        d.state_check = st_hist_check;
        d.state_finite = st_hist_finite;
        e[n++] = d;
        d = make(kScr, hook_bit(kHookSB) | hook_bit(kHookSE), h_scr);
        d.state_class = MIYURA_EXT_STATE_SCRATCH;
        d.state_bytes = st_scr_bytes;
        e[n++] = d;
        d = make(kBadp, 0u, h_noop, nullptr, "TCP");
        d.check_params = chk_badp;
        e[n++] = d;
        d = make(kBlk, hook_bit(kHookCP), h_blk);
        d.flags |= kExtFrameBlocks;
        d.check_block = blk_blk;
        e[n++] = d;
        d = make(kVCA, hook_bit(kHookCA), h_vca, kDefVCA, "TCTT");
        d.check_params = chk_vca;
        e[n++] = d;
        e[n++] = make(kVCV, hook_bit(kHookCV), h_vcv);
        e[n++] = make(kVHitC, hook_bit(kHookCC), h_vhitc);
        e[n++] = make(kVHitB, hook_bit(kHookBX2), h_vhitb);
        d = make(kVFJ, hook_bit(kHookFJ), h_vfj);
        d.flags |= kExtFrameBlocks;
        d.check_block = blk_vfj;
        e[n++] = d;
        d = make(kVNaN, hook_bit(kHookCP), h_vnan);
        d.flags |= kExtFrameBlocks;
        d.check_block = blk_vnan;
        e[n++] = d;
        d = make(kFProf, 0u, h_noop);
        d.profile_mask = 1u << 4u;
        e[n++] = d;
    }
};
const Table& table() {
    static const Table t;
    return t;
}

// per hook, REC, then the E-* fixture of the hook, then the listed rows. MOVE-D is in no section.
struct Prio {
    uint32_t row[kHookCount][8];
    uint32_t n[kHookCount];
    Prio() {
        for (uint32_t h = 0; h < kHookCount; ++h) {
            n[h] = 0u;
            row[h][n[h]++] = kRec;
            row[h][n[h]++] = kE0 + h;
        }
        auto add = [&](ExtHook h, uint32_t id) { row[h][n[h]++] = id; };
        add(kHookCP, kMoveB);
        add(kHookCP, kMoveC);
        add(kHookCP, kMoveA);
        add(kHookCP, kBlk);
        add(kHookCP, kVNaN);
        add(kHookBX1, kMoveB);
        add(kHookBX1, kMoveC);
        add(kHookBX1, kMoveA);
        add(kHookCA, kVCA);
        add(kHookCV, kVCV);
        add(kHookCC, kVHitC);
        add(kHookBX2, kVHitB);
        add(kHookFJ, kVFJ);
        add(kHookSB, kScr);
        add(kHookSE, kScr);
        add(kHookSE, kHist);
        add(kHookFC, kHist);
    }
};
const Prio& prio() {
    static const Prio p;
    return p;
}

}  // namespace

uint32_t ext_fixture_count() { return table().n; }
const ExtDesc* ext_fixture_entry(uint32_t i) { return &table().e[i]; }
const uint32_t* ext_fixture_table(ExtHook h, uint32_t* n) {
    *n = prio().n[h];
    return prio().row[h];
}

namespace xtest {
void set_rec_sink(RecSink f, void* user) {
    g_rec = f;
    g_rec_user = user;
}
void set_scr_sink(ScrSink f, void* user) {
    g_scr = f;
    g_scr_user = user;
}
}  // namespace xtest

}  // namespace miyura

#endif  // MIYURA_ENABLE_TEST_FIXTURES
