// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// M6：批量步进 miyura_step_batch 的独立核对测试。全部经公开 C ABI。
// 依据：规格（含）；一致性检查、
//       （仅“批 [A, B] 中 A 风含 NaN”一句）、（批量句柄部分）。
// 模型：tu::hanging_chain（单链悬垂、外部父链、MANUAL_ONLY）。

#include <array>
#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

using namespace tu;

namespace {

constexpr uint32_t kNone = 0xFFFFFFFFu;  // UINT32_MAX
constexpr uint32_t kNodeCount = 5;       // hanging_chain 节点数，外力数组长度为 kNodeCount - 1

// 持有一个实例及其模型；done 为已完成步数，下一帧 frame_index 必须为 done + 1
struct Inst {
    Model m;
    MiyuraInstance* h = nullptr;
    uint64_t done = 0;

    explicit Inst(Model mm) : m(std::move(mm)) {
        m.finalize();
        CHECK_EQ(miyura_create(&m.cfg, &h), MIYURA_OK);
    }
    ~Inst() { miyura_destroy(h); }
    Inst(const Inst&) = delete;
    Inst& operator=(const Inst&) = delete;

    uint32_t nodes() const { return total_nodes(m); }
};

using Group = std::vector<std::unique_ptr<Inst>>;
using Refs = std::vector<Inst*>;
using Edit = std::function<void(int, Frame&)>;

Refs refs(const Group& g) {
    Refs r;
    for (auto& p : g) r.push_back(p.get());
    return r;
}

// 预跑 k 帧使初态相异；同一 k 产生的两个实例状态逐位相同
std::unique_ptr<Inst> make_inst(int k) {
    auto in = std::make_unique<Inst>(hanging_chain(kNodeCount, 0.1f));
    for (int j = 0; j < k; ++j) {
        Frame f = make_frame(in->m, in->done + 1, 1.0f);
        f.parents[0] = mat_rot_z(0.1 * k, 0.0f, 1.0f, 0.0f);
        f.finalize();
        Output o(in->nodes(), 0);
        CHECK_EQ(miyura_step(in->h, &f.in, &o.out), MIYURA_OK);
        ++in->done;
    }
    return in;
}

Group make_group() {
    Group g;
    for (int k = 0; k < 4; ++k) g.push_back(make_inst(k));
    return g;
}

// 一次批量调用所需的全部数组。frames 预先 reserve，保证 Frame 内部指针与 outs 缓冲不因扩容失效。
struct Prepared {
    std::vector<Frame> frames;
    std::vector<Output> outs;
    std::vector<MiyuraInstance*> h;
    std::vector<MiyuraFrameInput> in;
    std::vector<MiyuraFrameOutput> out;
};

void prepare(const Refs& v, uint64_t t, Prepared& p, const Edit& edit = Edit()) {
    p = Prepared{};
    p.frames.reserve(v.size());
    p.outs.reserve(v.size());
    for (size_t k = 0; k < v.size(); ++k) {
        const Inst& I = *v[k];
        p.frames.push_back(make_frame(I.m, I.done + 1, 1.0f + 0.25f * static_cast<float>(t)));
        Frame& f = p.frames.back();
        f.parents[0] = mat_rot_z(0.05 * static_cast<double>(t) + 0.1 * static_cast<double>(k), 0.0f, 1.0f, 0.0f);
        if (edit) edit(static_cast<int>(k), f);
        f.finalize();
        p.outs.emplace_back(I.nodes(), 0);
        p.h.push_back(I.h);
        p.in.push_back(f.in);
        p.out.push_back(p.outs.back().out);
    }
}

MiyuraStatus run_batch(Prepared& p, uint32_t count, uint32_t* idx) {
    return miyura_step_batch(p.h.data(), p.in.data(), p.out.data(), count, idx);
}

void fill_sentinel(Prepared& p, std::vector<std::vector<uint8_t>>& sentinel) {
    sentinel.clear();
    for (auto& o : p.outs) {
        o.fill(0xA5);
        sentinel.push_back(o.bytes());
    }
}

std::vector<uint8_t> state_of(const MiyuraInstance* h) {
    uint32_t n = 0;
    CHECK_EQ(miyura_query_state_size(h, &n), MIYURA_OK);
    std::vector<uint8_t> b(n);
    CHECK_EQ(miyura_save_state(h, b.data(), n), MIYURA_OK);
    return b;
}

std::vector<uint8_t> read_of(const MiyuraInstance* h, uint32_t nodes) {
    Output o(nodes, 0);
    CHECK_EQ(miyura_read_output(h, &o.out), MIYURA_OK);
    return o.bytes();
}

struct Snap {
    std::vector<std::vector<uint8_t>> state;
    std::vector<std::vector<uint8_t>> read;
};

Snap snap(const Refs& v) {
    Snap s;
    for (Inst* i : v) {
        s.state.push_back(state_of(i->h));
        s.read.push_back(read_of(i->h, i->nodes()));
    }
    return s;
}

void expect_same(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b, const char* what, int line) {
    long where = -1;
    ++tfw::checks();
    if (!tfw::bytes_equal(a, b, &where))
        tfw::report_fail(__FILE__, line, std::string(what) + " differs at offset " + std::to_string(where));
}

void expect_snap_same(const Snap& a, const Snap& b, int line) {
    for (size_t k = 0; k < a.state.size(); ++k) {
        expect_same(a.state[k], b.state[k], "state block (instance)", line);
        expect_same(a.read[k], b.read[k], "read_output (instance)", line);
    }
}

void expect_outputs_sentinel(const Prepared& p, const std::vector<std::vector<uint8_t>>& sentinel, int line) {
    for (size_t k = 0; k < p.outs.size(); ++k)
        expect_same(p.outs[k].bytes(), sentinel[k], "output buffer written on failure", line);
}

#define EXPECT_SNAP_SAME(a, b) expect_snap_same((a), (b), __LINE__)
#define EXPECT_OUTPUTS_SENTINEL(p, s) expect_outputs_sentinel((p), (s), __LINE__)

}  // namespace

// 批量与逐个单步逐位等价（输出与最终状态块），连续 10 批
TEST(c7_4_batch_matches_single_steps) {
    Group A = make_group();
    Group B = make_group();
    Refs ra = refs(A), rb = refs(B);
    for (size_t k = 0; k < A.size(); ++k) expect_same(state_of(A[k]->h), state_of(B[k]->h), "initial state", __LINE__);

    for (uint64_t t = 0; t < 10; ++t) {
        Prepared pa, pb;
        prepare(ra, t, pa);
        prepare(rb, t, pb);
        uint32_t idx = 0;
        CHECK_EQ(run_batch(pa, 4, &idx), MIYURA_OK);
        CHECK_EQ(idx, kNone);
        for (size_t k = 0; k < 4; ++k) ++A[k]->done;

        for (size_t k = 0; k < 4; ++k) {
            CHECK_EQ(miyura_step(B[k]->h, &pb.in[k], &pb.outs[k].out), MIYURA_OK);
            ++B[k]->done;
            expect_same(pa.outs[k].bytes(), pb.outs[k].bytes(), "batch output vs single-step output", __LINE__);
            expect_same(state_of(A[k]->h), state_of(B[k]->h), "batch state vs single-step state", __LINE__);
        }
    }
}

// （NaN 段）：下标 2 含 NaN 风 → INVALID_DOMAIN，首错下标 2，4 实例与 4 输出缓冲均不变
TEST(c7_5_batch_nan_rolls_back_everything) {
    Group g = make_group();
    Refs r = refs(g);
    Snap before = snap(r);
    Prepared p;
    prepare(r, 0, p, [](int k, Frame& f) {
        if (k == 2) {
            f.ctl[0].has_wind_override = 1;
            f.ctl[0].wind_override.x = tfw::ffrom(0x7fc00000u);
        }
    });
    std::vector<std::vector<uint8_t>> sentinel;
    fill_sentinel(p, sentinel);
    uint32_t idx = 0;
    CHECK_EQ(run_batch(p, 4, &idx), MIYURA_ERR_INVALID_DOMAIN);
    CHECK_EQ(idx, 2u);
    EXPECT_OUTPUTS_SENTINEL(p, sentinel);
    EXPECT_SNAP_SAME(before, snap(r));
}

// 批句（仅 A 风含 NaN 一句）：[A, B]，A 为 NaN → INVALID_DOMAIN，首错下标 0。
// 注：该句原文的前提是 B 被占用；本测试不构造并发占用，只验证 A 先于 B 被检出的次序。
// 对称情形（仅 B 为 NaN）的首错下标为 1。
TEST(c7_19_batch_first_failure_index_order) {
    Group g = make_group();
    Refs r = refs(g);
    Refs two = {r[0], r[1]};
    Snap before = snap(two);
    {
        Prepared p;
        prepare(two, 0, p, [](int k, Frame& f) {
            if (k == 0) {
                f.ctl[0].has_wind_override = 1;
                f.ctl[0].wind_override.x = tfw::ffrom(0x7fc00000u);
            }
        });
        uint32_t idx = 0;
        CHECK_EQ(run_batch(p, 2, &idx), MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(idx, 0u);
    }
    {
        Prepared p;
        prepare(two, 0, p, [](int k, Frame& f) {
            if (k == 1) {
                f.ctl[0].has_wind_override = 1;
                f.ctl[0].wind_override.x = tfw::ffrom(0x7fc00000u);
            }
        });
        uint32_t idx = 0;
        CHECK_EQ(run_batch(p, 2, &idx), MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(idx, 1u);
    }
    EXPECT_SNAP_SAME(before, snap(two));
}

// （句柄段）：[A, B, A, C] → DUPLICATE_HANDLE，首错下标 2，整批不执行
TEST(c7_5_batch_duplicate_handle_runs_nothing) {
    Group g = make_group();
    Refs r = refs(g);
    Snap before = snap(r);
    Prepared p;
    prepare(r, 0, p);
    std::vector<std::vector<uint8_t>> sentinel;
    fill_sentinel(p, sentinel);
    p.h = {r[0]->h, r[1]->h, r[0]->h, r[2]->h};
    uint32_t idx = 0;
    CHECK_EQ(run_batch(p, 4, &idx), MIYURA_ERR_DUPLICATE_HANDLE);
    CHECK_EQ(idx, 2u);
    EXPECT_OUTPUTS_SENTINEL(p, sentinel);
    EXPECT_SNAP_SAME(before, snap(r));
}

// count == 0 先于数组指针判定；count == 1 且 outputs == NULL → NULL_POINTER
TEST(c7_17_batch_count_and_null_arrays) {
    Group g = make_group();
    Refs r = refs(g);
    Snap before = snap(r);
    Prepared p;
    prepare(r, 0, p);
    uint32_t idx = 0;

    idx = 0;
    CHECK_EQ(miyura_step_batch(nullptr, nullptr, nullptr, 0, &idx), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(idx, kNone);

    idx = 0;  // count == 0 时即使数组有效也先报 INVALID_ARGUMENT
    CHECK_EQ(miyura_step_batch(p.h.data(), p.in.data(), p.out.data(), 0, &idx), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(idx, kNone);

    idx = 0;
    CHECK_EQ(miyura_step_batch(p.h.data(), p.in.data(), nullptr, 1, &idx), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(idx, kNone);

    idx = 0;
    CHECK_EQ(miyura_step_batch(nullptr, p.in.data(), p.out.data(), 1, &idx), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(idx, kNone);

    idx = 0;
    CHECK_EQ(miyura_step_batch(p.h.data(), nullptr, p.out.data(), 1, &idx), MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(idx, kNone);

    EXPECT_SNAP_SAME(before, snap(r));
}

// （批量部分）：多组重复句柄的首错下标
TEST(c7_21_batch_duplicate_patterns) {
    Group g = make_group();
    Refs r = refs(g);
    Snap before = snap(r);
    Prepared p;
    prepare(r, 0, p);
    const std::array<std::array<int, 4>, 3> pats = {{{0, 1, 0, 1}, {0, 0, 1, 1}, {0, 1, 1, 0}}};
    const std::array<uint32_t, 3> want = {2u, 1u, 2u};
    for (size_t c = 0; c < pats.size(); ++c) {
        for (size_t j = 0; j < 4; ++j) p.h[j] = r[static_cast<size_t>(pats[c][j])]->h;
        uint32_t idx = 0;
        CHECK_EQ(run_batch(p, 4, &idx), MIYURA_ERR_DUPLICATE_HANDLE);
        CHECK_EQ(idx, want[c]);
    }
    EXPECT_SNAP_SAME(before, snap(r));
}

// 计算期非有限数：下标 1 的节点外力 3e38f 使计算溢出 → NON_FINITE_COMPUTATION，整批回滚
TEST(batch_compute_overflow_rolls_back_everything) {
    Group g = make_group();
    Refs r = refs(g);
    Snap before = snap(r);
    Prepared p;
    prepare(r, 0, p, [](int k, Frame& f) {
        if (k == 1) f.forces[0].assign(kNodeCount - 1, MiyuraVec3{3.0e38f, 3.0e38f, 3.0e38f});
    });
    std::vector<std::vector<uint8_t>> sentinel;
    fill_sentinel(p, sentinel);
    uint32_t idx = 0;
    CHECK_EQ(run_batch(p, 4, &idx), MIYURA_ERR_NON_FINITE_COMPUTATION);
    CHECK_EQ(idx, 1u);
    EXPECT_OUTPUTS_SENTINEL(p, sentinel);
    EXPECT_SNAP_SAME(before, snap(r));
}

// 批内有一个实例 skip == 1：返回 OK；该实例输出等于其 read_output 且状态不变；其余实例与单步结果逐位一致
TEST(batch_skip_member_is_passthrough) {
    Group g = make_group();
    Group c = make_group();
    Refs r = refs(g), rc = refs(c);
    const Edit skip1 = [](int k, Frame& f) {
        if (k == 1) f.in.skip = 1;
    };

    Refs one = {r[1]};
    Snap before = snap(one);
    Prepared p;
    prepare(r, 0, p, skip1);
    uint32_t idx = 0;
    CHECK_EQ(run_batch(p, 4, &idx), MIYURA_OK);
    CHECK_EQ(idx, kNone);
    for (size_t k = 0; k < 4; ++k) {
        if (k != 1) ++g[k]->done;
    }
    expect_same(p.outs[1].bytes(), before.read[0], "skipped member output vs read_output", __LINE__);
    EXPECT_SNAP_SAME(before, snap(one));

    Prepared q;
    prepare(rc, 0, q, skip1);
    for (size_t k = 0; k < 4; ++k) {
        if (k == 1) continue;
        CHECK_EQ(miyura_step(rc[k]->h, &q.in[k], &q.outs[k].out), MIYURA_OK);
        ++rc[k]->done;
        expect_same(p.outs[k].bytes(), q.outs[k].bytes(), "advancing member output vs single step", __LINE__);
        expect_same(state_of(r[k]->h), state_of(rc[k]->h), "advancing member state vs single step", __LINE__);
    }
}

// out_first_error_index 为 NULL 时各失败情形返回码不变且不崩溃
TEST(batch_null_index_pointer_keeps_codes) {
    Group g = make_group();
    Refs r = refs(g);
    Snap before = snap(r);
    Prepared p;
    prepare(r, 0, p);

    CHECK_EQ(miyura_step_batch(p.h.data(), p.in.data(), p.out.data(), 0, nullptr), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_step_batch(nullptr, nullptr, nullptr, 0, nullptr), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(miyura_step_batch(p.h.data(), p.in.data(), nullptr, 1, nullptr), MIYURA_ERR_NULL_POINTER);

    Prepared dup;
    prepare(r, 0, dup);
    dup.h = {r[0]->h, r[1]->h, r[0]->h, r[2]->h};
    CHECK_EQ(miyura_step_batch(dup.h.data(), dup.in.data(), dup.out.data(), 4, nullptr), MIYURA_ERR_DUPLICATE_HANDLE);

    Prepared nan;
    prepare(r, 0, nan, [](int k, Frame& f) {
        if (k == 2) {
            f.ctl[0].has_wind_override = 1;
            f.ctl[0].wind_override.x = tfw::ffrom(0x7fc00000u);
        }
    });
    CHECK_EQ(miyura_step_batch(nan.h.data(), nan.in.data(), nan.out.data(), 4, nullptr), MIYURA_ERR_INVALID_DOMAIN);

    Prepared ovf;
    prepare(r, 0, ovf, [](int k, Frame& f) {
        if (k == 1) f.forces[0].assign(kNodeCount - 1, MiyuraVec3{3.0e38f, 3.0e38f, 3.0e38f});
    });
    CHECK_EQ(miyura_step_batch(ovf.h.data(), ovf.in.data(), ovf.out.data(), 4, nullptr),
             MIYURA_ERR_NON_FINITE_COMPUTATION);

    EXPECT_SNAP_SAME(before, snap(r));
}

TFW_MAIN()
