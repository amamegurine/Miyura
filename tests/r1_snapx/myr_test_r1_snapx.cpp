// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <windows.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "common/myr_sha256.h"
#include "miyura/miyura.h"
#include "r1_scene.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu2;

namespace {

std::string g_base = MYR_DLL_BASE;
std::string g_new = MYR_DLL_NEW;

struct Api {
    HMODULE h = nullptr;
    std::string path;
    decltype(&miyura_create) create = nullptr;
    decltype(&miyura_destroy) destroy = nullptr;
    decltype(&miyura_step) step = nullptr;
    decltype(&miyura_snapshot_size) size = nullptr;
    decltype(&miyura_snapshot_save) save = nullptr;
    decltype(&miyura_snapshot_load) load = nullptr;
    bool ok() const { return h && create && destroy && step && size && save && load; }
};

template <class F>
void sym(HMODULE h, const char* n, F* f) {
    *f = reinterpret_cast<F>(reinterpret_cast<void*>(GetProcAddress(h, n)));
}

Api load_api(const std::string& path) {
    Api a;
    a.path = path;
    a.h = LoadLibraryExA(path.c_str(), nullptr, LOAD_WITH_ALTERED_SEARCH_PATH);
    if (!a.h) return a;
    sym(a.h, "miyura_create", &a.create);
    sym(a.h, "miyura_destroy", &a.destroy);
    sym(a.h, "miyura_step", &a.step);
    sym(a.h, "miyura_snapshot_size", &a.size);
    sym(a.h, "miyura_snapshot_save", &a.save);
    sym(a.h, "miyura_snapshot_load", &a.load);
    return a;
}

Api& base() {
    static Api a = load_api(g_base);
    return a;
}
Api& fresh() {
    static Api a = load_api(g_new);
    return a;
}

bool apis_ok() {
    ++tfw::checks();
    if (base().ok() && fresh().ok()) {
        // two distinct modules (a same-named DLL from another folder must not resolve to the one already loaded)
        ++tfw::checks();
        if (base().h == fresh().h || base().create == fresh().create) {
            tfw::report_fail(__FILE__, __LINE__, "both paths resolved to the same module");
            return false;
        }
        return true;
    }
    tfw::report_fail(__FILE__, __LINE__, "cannot load " + g_base + " or " + g_new);
    return false;
}

struct Inst {
    Api* api;
    MiyuraInstance* p = nullptr;
    Inst(Api& a, const MiyuraModelDesc* d) : api(&a) { CHECK_EQ(a.create(d, &p), MIYURA_OK); }
    ~Inst() {
        if (p) api->destroy(p);
    }
    std::vector<uint8_t> snap() const {
        size_t n = 0, w = 0;
        CHECK_EQ(api->size(p, &n), MIYURA_OK);
        std::vector<uint8_t> b(n);
        CHECK_EQ(api->save(p, b.data(), n, &w), MIYURA_OK);
        return b;
    }
};

struct SceneDesc {
    AllKinds all;
    ModelBuilder chain;
    // Descriptors as a 2.0 caller fills them (abi_minor 0), so both libraries accept them.
    const MiyuraModelDesc* desc(int which) {
        if (which == 0) {
            all.desc();
            all.mb.desc.abi_minor = 0u;
            return &all.mb.desc;
        }
        chain.desc.root_transform_slot_count = 3u;
        chain.desc.collider_transform_slot_count = 2u;
        chain.add_hanging_chain(7, 0.04f);
        chain.finalize();
        chain.desc.abi_minor = 0u;
        return &chain.desc;
    }
};

// Runs frames [from, to) on inst; appends every status and chain output to rec.
void run(Inst& in, uint32_t from, uint32_t to, std::vector<uint8_t>* rec) {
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
        const MiyuraStatus st = in.api->step(in.p, &fb.in, &out);
        const int32_t s32 = static_cast<int32_t>(st);
        rec->insert(rec->end(), reinterpret_cast<const uint8_t*>(&s32), reinterpret_cast<const uint8_t*>(&s32) + 4);
        rec->insert(rec->end(), reinterpret_cast<uint8_t*>(chain.data()),
                    reinterpret_cast<uint8_t*>(chain.data() + chain.size()));
        rec->insert(rec->end(), reinterpret_cast<uint8_t*>(sheet.data()),
                    reinterpret_cast<uint8_t*>(sheet.data() + sheet.size()));
    }
}

void exchange(Api& writer, Api& reader, int which) {
    SceneDesc sd;
    const MiyuraModelDesc* d = sd.desc(which);
    Inst w(writer, d);
    if (!w.p) return;
    std::vector<uint8_t> pre, tail_w, tail_r;
    run(w, 0, 30, &pre);
    const std::vector<uint8_t> s30 = w.snap();
    run(w, 30, 70, &tail_w);
    const std::vector<uint8_t> end_w = w.snap();

    Inst r(reader, d);
    if (!r.p) return;
    CHECK_EQ(reader.load(r.p, s30.data(), s30.size()), MIYURA_OK);
    CHECK(r.snap() == s30);  // the reader writes back the same bytes
    run(r, 30, 70, &tail_r);
    CHECK(tail_r == tail_w);
    CHECK(r.snap() == end_w);
}

// ---- item 3 ----
struct Pair {
    Inst a, b;  // base, new
    std::vector<uint8_t> good;
    Pair(const MiyuraModelDesc* d) : a(base(), d), b(fresh(), d) {}
};

uint32_t g_cases = 0;

void put_u32(std::vector<uint8_t>& v, size_t off, uint32_t x) {
    if (off + 4 <= v.size()) std::memcpy(v.data() + off, &x, 4);
}
void rehash(std::vector<uint8_t>& v) {
    if (v.size() >= 32) miyura::sha256(v.data(), v.size() - 32, v.data() + v.size() - 32);
}

void same_code(Pair& p, const std::vector<uint8_t>& buf, const char* what, size_t i) {
    ++g_cases;
    const std::vector<uint8_t> sa0 = p.a.snap(), sb0 = p.b.snap();
    const uint8_t* data = buf.empty() ? reinterpret_cast<const uint8_t*>("") : buf.data();
    const MiyuraStatus ra = base().load(p.a.p, data, buf.size());
    const MiyuraStatus rb = fresh().load(p.b.p, data, buf.size());
    const std::vector<uint8_t> sa1 = p.a.snap(), sb1 = p.b.snap();
    ++tfw::checks();
    if (ra != rb || sa1 != sb1 || (ra != MIYURA_OK && (sa1 != sa0 || sb1 != sb0))) {
        tfw::report_fail(__FILE__, __LINE__,
                         std::string(what) + " #" + std::to_string(i) + ": 2.0 " + std::to_string(ra) + " vs 2.1 " +
                             std::to_string(rb));
    }
    if (ra == MIYURA_OK || rb == MIYURA_OK) {  // put both back
        CHECK_EQ(base().load(p.a.p, p.good.data(), p.good.size()), MIYURA_OK);
        CHECK_EQ(fresh().load(p.b.p, p.good.data(), p.good.size()), MIYURA_OK);
    }
}

void mutations(int which) {
    SceneDesc sd;
    const MiyuraModelDesc* d = sd.desc(which);
    Pair p(d);
    if (!p.a.p || !p.b.p) return;
    std::vector<uint8_t> scratch;
    run(p.a, 0, 25, &scratch);
    run(p.b, 0, 25, &scratch);
    p.good = p.a.snap();
    CHECK(p.good == p.b.snap());
    // a state different from the snapshot, so a successful load is visible
    run(p.a, 25, 27, &scratch);
    run(p.b, 25, 27, &scratch);
    const size_t n = p.good.size();

    same_code(p, p.good, "unchanged", 0);
    for (size_t i = 0; i < n; ++i) {  // every byte flipped (bit 0 and all bits)
        std::vector<uint8_t> v = p.good;
        v[i] ^= (i & 1u) ? 0xFFu : 0x01u;
        same_code(p, v, "flip", i);
    }
    for (size_t len = 0; len < n; len += (len < 128 ? 1 : 7)) {
        std::vector<uint8_t> v(p.good.begin(), p.good.begin() + static_cast<long>(len));
        same_code(p, v, "truncate", len);
    }
    for (size_t extra : {1u, 4u, 31u, 32u, 64u, 1000u}) {
        std::vector<uint8_t> v = p.good;
        v.resize(n + extra, 0u);
        same_code(p, v, "extend", extra);
        rehash(v);
        same_code(p, v, "extend+rehash", extra);
    }
    // targeted header edits, raw and with the trailer fixed up
    const char* magics[] = {"SOYOGIST", "MIYURASX", "miyurast", "\0\0\0\0\0\0\0\0"};
    for (const char* m : magics) {
        std::vector<uint8_t> v = p.good;
        std::memcpy(v.data(), m, 8);
        same_code(p, v, "magic", 0);
    }
    const struct {
        size_t off;
        uint32_t val;
    } edits[] = {{8, 1}, {8, 3}, {8, 0xFFFFFFFFu}, {12, 1}, {12, 3}, {16, 1}, {16, 2}, {16, 0xFFFFFFFFu},
                 {20, 0}, {20, 64}, {20, static_cast<uint32_t>(n)}, {56, 1}, {60, 1}, {24, 0}, {40, 0x12345678u}};
    for (const auto& e : edits) {
        std::vector<uint8_t> v = p.good;
        put_u32(v, e.off, e.val);
        same_code(p, v, "header", e.off);
        rehash(v);
        same_code(p, v, "header+rehash", e.off);
    }
    // content edits behind a valid trailer: header words and float / byte fields of the base state (offset 64)
    const uint32_t nan = 0x7FC00000u, inf = 0x7F800000u, neg = 0xBF800000u;
    const struct {
        size_t off;
        uint32_t val;
    } content[] = {{64 + 8, nan},  {64 + 8, neg},  {64 + 12, inf}, {64 + 12, neg}, {64 + 16, 2u}, {64 + 20, 1u},
                   {64 + 32, nan}, {64 + 36, inf}, {64 + 0, 0xFFFFFFFFu}};
    for (const auto& c : content) {
        std::vector<uint8_t> v = p.good;
        put_u32(v, c.off, c.val);
        rehash(v);
        same_code(p, v, "content", c.off);
    }
    for (size_t off = 64; off + 4 + 32 <= n; off += 4) {  // a NaN written at every word of the base state
        std::vector<uint8_t> v = p.good;
        put_u32(v, off, nan);
        rehash(v);
        same_code(p, v, "nan-word", off);
    }
    for (size_t off = 64; off + 32 < n; off += 1) {  // 0x05 at every byte (byte fields, padding, float bytes)
        std::vector<uint8_t> v = p.good;
        v[off] = 0x05u;
        rehash(v);
        same_code(p, v, "byte05", off);
    }
    // random multi-byte mutations
    uint64_t s = 0x9E3779B97F4A7C15ull + static_cast<uint64_t>(which);
    auto rnd = [&s]() {
        s ^= s << 13;
        s ^= s >> 7;
        s ^= s << 17;
        return s;
    };
    for (int i = 0; i < 3000; ++i) {
        std::vector<uint8_t> v = p.good;
        const int k = 1 + static_cast<int>(rnd() % 4u);
        for (int j = 0; j < k; ++j) v[rnd() % n] = static_cast<uint8_t>(rnd());
        if (rnd() & 1u) rehash(v);
        same_code(p, v, "random", static_cast<size_t>(i));
    }
}

}  // namespace

TEST(sn_6_2_v2_exchange_base_to_new) {
    if (!apis_ok()) return;
    exchange(base(), fresh(), 0);
    exchange(base(), fresh(), 1);
}

TEST(sn_6_2_v2_exchange_new_to_base) {
    if (!apis_ok()) return;
    exchange(fresh(), base(), 0);
    exchange(fresh(), base(), 1);
}

TEST(sn_6_3_v2_return_codes_match_2_0) {
    if (!apis_ok()) return;
    mutations(0);
    mutations(1);
    std::printf("  %u mutated snapshots compared\n", g_cases);
}

int main(int argc, char** argv) {
    if (argc >= 3 && argv[1][0] != '-') {
        g_base = argv[1];
        g_new = argv[2];
        std::printf("base %s\nnew  %s\n", g_base.c_str(), g_new.c_str());
        argv[2] = argv[0];
        argc -= 2;
        argv += 2;
    }
    return tfw::run_all(argc, argv);
}
