// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <xmmintrin.h>

#include <atomic>
#include <cfloat>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <string>
#include <thread>
#include <vector>

#include "miyura/miyura.h"
#include "test_util.h"
#include "tfw.h"

static inline bool miyura_ext_order_ok(const MiyuraExtensionVersion& a, const MiyuraExtensionVersion& b) {
    return a.extension_id < b.extension_id || (a.extension_id == b.extension_id && a.version < b.version);
}

using namespace tu;

namespace {

using Bytes = std::vector<uint8_t>;

[[maybe_unused]] static bool ext_list_ok(const MiyuraVersionInfo& v) {
    if ((v.supported_extension_count == 0u) != (v.supported_extensions == nullptr)) return false;
    for (uint32_t i = 0; i < v.supported_extension_count; ++i) {
        if (v.supported_extensions[i].version < 1u) return false;
        if (i > 0 && !miyura_ext_order_ok(v.supported_extensions[i - 1], v.supported_extensions[i])) return false;
    }
    return true;
}
static bool ext_supported(uint32_t id) {
    MiyuraVersionInfo v{};
    v.struct_size = sizeof v;
    if (miyura_query_version(&v) != MIYURA_OK) return false;
    for (uint32_t i = 0; i < v.supported_extension_count; ++i)
        if (v.supported_extensions[i].extension_id == id) return true;
    return false;
}
static uint32_t ext_unimplemented_id() {
    for (uint32_t id = 12; id >= 1; --id)
        if (!ext_supported(id)) return id;
    return 13u;
}

void expect(const std::string& what, MiyuraStatus got, MiyuraStatus want) {
    ++tfw::checks();
    if (got != want)
        tfw::report_fail(__FILE__, __LINE__,
                         what + ": got " + std::to_string(got) + " want " + std::to_string(want));
}

MiyuraInstance* const kSentinelHandle = reinterpret_cast<MiyuraInstance*>(0x1234);

Bytes bytes_of(const void* p, size_t n) {
    const uint8_t* b = static_cast<const uint8_t*>(p);
    return Bytes(b, b + n);
}

struct Ext {
    std::vector<uint64_t> w;
    unsigned char* p() { return reinterpret_cast<unsigned char*>(w.data()); }
    const unsigned char* p() const { return reinterpret_cast<const unsigned char*>(w.data()); }
};

Ext ext_bytes(size_t n) {
    Ext e;
    e.w.assign((n + 7) / 8 + 1, 0);
    return e;
}

Ext ext_fill(size_t n, uint8_t b) {
    Ext e = ext_bytes(n);
    std::memset(e.p(), b, n);
    return e;
}

template <class T>
T* as(Ext& e) {
    return reinterpret_cast<T*>(e.p());
}

template <class T>
const T* cas(const Ext& e) {
    return reinterpret_cast<const T*>(e.p());
}

template <class T>
Ext ext_one(const T& v, uint32_t sz) {
    size_t cap = (sz > sizeof(T) ? sz : sizeof(T)) + 16;
    Ext e = ext_bytes(cap);
    std::memcpy(e.p(), &v, sizeof(T));
    std::memcpy(e.p(), &sz, sizeof sz);
    return e;
}

template <class T>
Ext ext_arr(const T* arr, const std::vector<uint32_t>& sizes, uint32_t stride) {
    size_t step = stride > sizeof(T) ? stride : sizeof(T);
    Ext e = ext_bytes(step * sizes.size() + sizeof(T) + 16);
    for (size_t i = 0; i < sizes.size(); ++i) {
        std::memcpy(e.p() + i * stride, &arr[i], sizeof(T));
        std::memcpy(e.p() + i * stride, &sizes[i], sizeof(uint32_t));
    }
    return e;
}

struct Inst {
    MiyuraInstance* p = nullptr;
    explicit Inst(Model& m) {
        m.finalize();
        CHECK_EQ(miyura_create(&m.cfg, &p), MIYURA_OK);
    }
    ~Inst() {
        if (p) miyura_destroy(p);
    }
    Inst(const Inst&) = delete;
    Inst& operator=(const Inst&) = delete;
};

Model fixed_model(uint32_t nodes = 4) {
    Model m = hanging_chain(nodes, 0.1f);
    MiyuraTimeAdapterConfig& t = m.cfg.time_adapter;
    t.policy = MIYURA_TIME_POLICY_FIXED_SUBSTEP_INTERP;
    t.ref_frame_rate_hz = 64.0f;
    t.fixed_step_ref_frames = 1.0f;
    t.max_substeps = 4;
    return m;
}

MiyuraStatus create_status(const MiyuraInstanceConfig* c) {
    MiyuraInstance* i = nullptr;
    MiyuraStatus s = miyura_create(c, &i);
    if (s == MIYURA_OK)
        miyura_destroy(i);
    else
        CHECK(i == nullptr);
    return s;
}

MiyuraTimeAdvanceInput adv_of(const Frame& f) {
    MiyuraTimeAdvanceInput a{};
    a.struct_size = sizeof(MiyuraTimeAdvanceInput);
    a.role_wind = f.in.role_wind;
    a.external_parent_count = f.in.external_parent_count;
    a.chain_count = f.in.chain_count;
    a.collision_bone_count = f.in.collision_bone_count;
    a.dynamic_collider_count = f.in.dynamic_collider_count;
    a.external_parent_transforms = f.in.external_parent_transforms;
    a.chains = f.in.chains;
    a.collision_bones = f.in.collision_bones;
    a.dynamic_colliders = f.in.dynamic_colliders;
    return a;
}

MiyuraWarmupInput warm_of(const Frame& f) {
    MiyuraWarmupInput w{};
    w.struct_size = sizeof(MiyuraWarmupInput);
    w.role_wind = f.in.role_wind;
    w.external_parent_count = f.in.external_parent_count;
    w.chain_count = f.in.chain_count;
    w.collision_bone_count = f.in.collision_bone_count;
    w.dynamic_collider_count = f.in.dynamic_collider_count;
    w.external_parent_transforms = f.in.external_parent_transforms;
    w.chains = f.in.chains;
    w.collision_bones = f.in.collision_bones;
    w.dynamic_colliders = f.in.dynamic_colliders;
    return w;
}

Bytes snap_state(const MiyuraInstance* p) {
    uint32_t n = 0;
    miyura_query_state_size(p, &n);
    Bytes b(n, 0);
    miyura_save_state(p, b.data(), n);
    return b;
}

Bytes snap_output(const MiyuraInstance* p, const Model& m) {
    Output o(total_nodes(m), total_terminals(m));
    miyura_read_output(p, &o.out);
    return o.bytes();
}

void size_rules(const std::string& what, size_t v1,
                const std::function<MiyuraStatus(uint32_t, bool)>& run) {
    expect(what + " struct_size=0", run(0u, false), MIYURA_ERR_INVALID_STRUCT_SIZE);
    expect(what + " struct_size=v1-1", run(static_cast<uint32_t>(v1 - 1), false), MIYURA_ERR_INVALID_STRUCT_SIZE);
    expect(what + " struct_size=v1", run(static_cast<uint32_t>(v1), false), MIYURA_OK);
    expect(what + " struct_size=v1+8 zero tail", run(static_cast<uint32_t>(v1 + 8), false), MIYURA_OK);
    expect(what + " struct_size=v1+8 dirty tail", run(static_cast<uint32_t>(v1 + 8), true),
           MIYURA_ERR_INVALID_STRUCT_SIZE);
}

}

TEST(m8_c7_1_null_pointers_all_entries) {
    Model m = hanging_chain(4, 0.1f);
    Inst I(m);
    Model fm = fixed_model(4);
    Inst F(fm);
    Frame f = make_frame(m, 1, 1.0f);
    Output o(total_nodes(m), 0);
    o.fill(0xA5);
    const Bytes before = o.bytes();

    expect("C7-1 query_version(NULL)", miyura_query_version(nullptr), MIYURA_ERR_NULL_POINTER);

    MiyuraInstanceLayout L{};
    L.struct_size = sizeof L;
    const Bytes lb = bytes_of(&L, sizeof L);
    expect("C7-1 query_instance_layout(NULL, out)", miyura_query_instance_layout(nullptr, &L),
           MIYURA_ERR_NULL_POINTER);
    expect("C7-1 query_instance_layout(inst, NULL)", miyura_query_instance_layout(I.p, nullptr),
           MIYURA_ERR_NULL_POINTER);
    CHECK(bytes_of(&L, sizeof L) == lb);

    uint8_t dig[32];
    std::memset(dig, 0x3E, sizeof dig);
    const Bytes db = bytes_of(dig, sizeof dig);
    expect("C7-1 compute_model_digest(NULL, ...)", miyura_compute_model_digest(nullptr, 1u, dig),
           MIYURA_ERR_NULL_POINTER);
    expect("C7-1 compute_model_digest(model, NULL)", miyura_compute_model_digest(&m.desc, 1u, nullptr),
           MIYURA_ERR_NULL_POINTER);
    CHECK(bytes_of(dig, sizeof dig) == db);

    MiyuraInstance* made = kSentinelHandle;
    expect("C7-1 create(NULL, &out)", miyura_create(nullptr, &made), MIYURA_ERR_NULL_POINTER);
    CHECK(made == nullptr);
    expect("C7-1 create(&cfg, NULL)", miyura_create(&m.cfg, nullptr), MIYURA_ERR_NULL_POINTER);

    expect("C7-1 destroy(NULL)", miyura_destroy(nullptr), MIYURA_OK);

    MiyuraWarmupInput w = warm_of(f);
    expect("C7-1 warmup(NULL, ...)", miyura_warmup(nullptr, &w, 1u, &o.out), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 warmup(inst, NULL, ...)", miyura_warmup(I.p, nullptr, 1u, &o.out), MIYURA_ERR_NULL_POINTER);
    CHECK(o.bytes() == before);
    expect("C7-1 warmup(out_optional == NULL) is not an error", miyura_warmup(I.p, &w, 1u, nullptr), MIYURA_OK);

    expect("C7-1 set_deferred_warmup(NULL, 1)", miyura_set_deferred_warmup(nullptr, 1), MIYURA_ERR_NULL_POINTER);
    int32_t r = 0x5151;
    expect("C7-1 get_deferred_warmup(NULL, out)", miyura_get_deferred_warmup(nullptr, &r), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 get_deferred_warmup(inst, NULL)", miyura_get_deferred_warmup(I.p, nullptr), MIYURA_ERR_NULL_POINTER);
    CHECK(r == 0x5151);

    expect("C7-1 step(NULL, ...)", miyura_step(nullptr, &f.in, &o.out), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 step(inst, NULL, ...)", miyura_step(I.p, nullptr, &o.out), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 step(inst, in, NULL)", miyura_step(I.p, &f.in, nullptr), MIYURA_ERR_NULL_POINTER);
    CHECK(o.bytes() == before);

    MiyuraInstance* one[1] = {I.p};
    uint32_t idx = 0;
    idx = 0;
    expect("C7-1 step_batch(NULL instances)", miyura_step_batch(nullptr, &f.in, &o.out, 1u, &idx),
           MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(idx, UINT32_MAX);
    idx = 0;
    expect("C7-1 step_batch(NULL inputs)", miyura_step_batch(one, nullptr, &o.out, 1u, &idx),
           MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(idx, UINT32_MAX);
    idx = 0;
    expect("C7-1 step_batch(NULL outputs)", miyura_step_batch(one, &f.in, nullptr, 1u, &idx),
           MIYURA_ERR_NULL_POINTER);
    CHECK_EQ(idx, UINT32_MAX);
    idx = 0;
    expect("C7-1 step_batch(count 0, all NULL) INVALID_ARGUMENT first",
           miyura_step_batch(nullptr, nullptr, nullptr, 0u, &idx), MIYURA_ERR_INVALID_ARGUMENT);
    CHECK_EQ(idx, UINT32_MAX);
    CHECK(o.bytes() == before);

    expect("C7-1 read_output(NULL, out)", miyura_read_output(nullptr, &o.out), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 read_output(inst, NULL)", miyura_read_output(I.p, nullptr), MIYURA_ERR_NULL_POINTER);
    CHECK(o.bytes() == before);

    uint32_t nb = 0x7777;
    expect("C7-1 query_state_size(NULL, out)", miyura_query_state_size(nullptr, &nb), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 query_state_size(inst, NULL)", miyura_query_state_size(I.p, nullptr), MIYURA_ERR_NULL_POINTER);
    CHECK(nb == 0x7777);

    uint32_t sb = 0;
    miyura_query_state_size(I.p, &sb);
    Bytes buf(sb, 0x42);
    expect("C7-1 save_state(NULL, buf)", miyura_save_state(nullptr, buf.data(), sb), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 save_state(inst, NULL)", miyura_save_state(I.p, nullptr, sb), MIYURA_ERR_NULL_POINTER);
    CHECK(buf == Bytes(sb, 0x42));
    Bytes good = snap_state(I.p);
    expect("C7-1 load_state(NULL, buf)", miyura_load_state(nullptr, good.data(), sb), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 load_state(inst, NULL)", miyura_load_state(I.p, nullptr, sb), MIYURA_ERR_NULL_POINTER);

    uint8_t eq = 0x33;
    expect("C7-1 compare_state(NULL, b)", miyura_compare_state(nullptr, I.p, &eq), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 compare_state(a, NULL)", miyura_compare_state(I.p, nullptr, &eq), MIYURA_ERR_NULL_POINTER);
    expect("C7-1 compare_state(a, b, NULL)", miyura_compare_state(I.p, I.p, nullptr), MIYURA_ERR_NULL_POINTER);
    CHECK(eq == 0x33);

    MiyuraTimeAdvanceInput a = adv_of(f);
    uint32_t subs = 0x9999;
    expect("C7-1 advance_time(NULL, ...)", miyura_advance_time(nullptr, 0.0f, &a, &o.out, &subs),
           MIYURA_ERR_NULL_POINTER);
    expect("C7-1 advance_time(inst, 0, NULL, ...)", miyura_advance_time(F.p, 0.0f, nullptr, &o.out, &subs),
           MIYURA_ERR_NULL_POINTER);
    expect("C7-1 advance_time(inst, 0, in, NULL, ...)", miyura_advance_time(F.p, 0.0f, &a, nullptr, &subs),
           MIYURA_ERR_NULL_POINTER);
    CHECK(subs == 0x9999);
    CHECK(o.bytes() == before);
    expect("C7-1 advance_time(out_substeps_executed == NULL) is not an error",
           miyura_advance_time(F.p, 0.0f, &a, &o.out, nullptr), MIYURA_OK);

    expect("C7-1 destroy(NULL) again", miyura_destroy(nullptr), MIYURA_OK);
}

TEST(m8_c7_2_struct_size_instance_config) {
    size_rules("C7-2 InstanceConfig", sizeof(MiyuraInstanceConfig), [](uint32_t sz, bool dirty) {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        Ext e = ext_one(m.cfg, sz);
        if (dirty) e.p()[sizeof(MiyuraInstanceConfig) + 3] = 1;
        return create_status(cas<MiyuraInstanceConfig>(e));
    });
}

TEST(m8_c7_2_struct_size_model_desc) {
    size_rules("C7-2 ModelDesc", sizeof(MiyuraModelDesc), [](uint32_t sz, bool dirty) {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        Ext e = ext_one(m.desc, sz);
        if (dirty) e.p()[sizeof(MiyuraModelDesc) + 3] = 1;
        MiyuraInstanceConfig c = m.cfg;
        c.model = cas<MiyuraModelDesc>(e);
        return create_status(&c);
    });
}

TEST(m8_c7_2_struct_size_chain_desc) {
    size_rules("C7-2 ChainDesc", sizeof(MiyuraChainDesc), [](uint32_t sz, bool dirty) {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        Ext arr = ext_arr(m.chains.data(), std::vector<uint32_t>{sz}, sz);
        if (dirty) arr.p()[sizeof(MiyuraChainDesc) + 3] = 1;
        MiyuraModelDesc md = m.desc;
        md.chains = cas<MiyuraChainDesc>(arr);
        MiyuraInstanceConfig c = m.cfg;
        c.model = &md;
        return create_status(&c);
    });
}

TEST(m8_c7_2_struct_size_node_desc) {
    size_rules("C7-2 NodeDesc", sizeof(MiyuraNodeDesc), [](uint32_t sz, bool dirty) {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        Ext arr = ext_arr(m.nodes[0].data(), std::vector<uint32_t>(2, sz), sz);
        if (dirty) arr.p()[sizeof(MiyuraNodeDesc) + 3] = 1;
        MiyuraChainDesc ch = m.chains[0];
        ch.nodes = cas<MiyuraNodeDesc>(arr);
        MiyuraModelDesc md = m.desc;
        md.chains = &ch;
        MiyuraInstanceConfig c = m.cfg;
        c.model = &md;
        return create_status(&c);
    });
}

TEST(m8_c7_2_struct_size_frame_input) {
    size_rules("C7-2 FrameInput", sizeof(MiyuraFrameInput), [](uint32_t sz, bool dirty) {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Frame f = make_frame(m, 1, 1.0f);
        Ext e = ext_one(f.in, sz);
        if (dirty) e.p()[sizeof(MiyuraFrameInput) + 3] = 1;
        Output o(total_nodes(m), 0);
        return miyura_step(I.p, cas<MiyuraFrameInput>(e), &o.out);
    });
}

TEST(m8_c7_2_struct_size_warmup_input) {
    size_rules("C7-2 WarmupInput", sizeof(MiyuraWarmupInput), [](uint32_t sz, bool dirty) {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Frame f = make_frame(m, 1, 1.0f);
        MiyuraWarmupInput w = warm_of(f);
        Ext e = ext_one(w, sz);
        if (dirty) e.p()[sizeof(MiyuraWarmupInput) + 3] = 1;
        return miyura_warmup(I.p, cas<MiyuraWarmupInput>(e), 1u, nullptr);
    });
}

TEST(m8_c7_2_struct_size_time_advance_input) {
    size_rules("C7-2 TimeAdvanceInput", sizeof(MiyuraTimeAdvanceInput), [](uint32_t sz, bool dirty) {
        Model m = fixed_model(3);
        Inst I(m);
        Frame f = make_frame(m, 1, 1.0f);
        MiyuraTimeAdvanceInput a = adv_of(f);
        Ext e = ext_one(a, sz);
        if (dirty) e.p()[sizeof(MiyuraTimeAdvanceInput) + 3] = 1;
        Output o(total_nodes(m), 0);
        uint32_t subs = 0;
        return miyura_advance_time(I.p, 0.0f, cas<MiyuraTimeAdvanceInput>(e), &o.out, &subs);
    });
}

TEST(m8_c7_2_struct_size_frame_output) {
    size_rules("C7-2 FrameOutput", sizeof(MiyuraFrameOutput), [](uint32_t sz, bool dirty) {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Output o(total_nodes(m), 0);
        Ext e = ext_one(o.out, sz);
        if (dirty) e.p()[sizeof(MiyuraFrameOutput) + 3] = 1;
        return miyura_read_output(I.p, as<MiyuraFrameOutput>(e));
    });
}

TEST(m8_c7_2_frame_chain_array_stride) {
    Model m;
    m.add_chain(3, 0.1f);
    m.add_chain(3, 0.1f);
    Inst I(m);
    constexpr uint32_t kStride = sizeof(MiyuraChainFrameControl) + 8;
    auto run = [&](const std::vector<uint32_t>& sizes, int dirty_elem) {
        Frame f = make_frame(m, 1, 1.0f);
        Ext arr = ext_arr(f.ctl.data(), sizes, kStride);
        if (dirty_elem >= 0)
            arr.p()[static_cast<size_t>(dirty_elem) * kStride + sizeof(MiyuraChainFrameControl) + 3] = 1;
        f.in.chains = cas<MiyuraChainFrameControl>(arr);
        Output o(total_nodes(m), 0);
        return miyura_step(I.p, &f.in, &o.out);
    };
    expect("C7-2 chain[] uniform stride, zero tail", run({kStride, kStride}, -1), MIYURA_OK);
    expect("C7-2 chain[] element 1 dirty tail", run({kStride, kStride}, 1), MIYURA_ERR_INVALID_STRUCT_SIZE);
    expect("C7-2 chain[] mismatched element sizes", run({kStride, sizeof(MiyuraChainFrameControl)}, -1),
           MIYURA_ERR_INVALID_STRUCT_SIZE);
    expect("C7-2 chain[] element struct_size below v1", run({80u, 80u}, -1), MIYURA_ERR_INVALID_STRUCT_SIZE);
}

TEST(m8_c7_2_reserved_fields_nonzero) {
    {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Output o(total_nodes(m), 0);
        for (int k = 0; k < 2; ++k) {
            Frame f = make_frame(m, 1, 1.0f);
            f.in.reserved[k] = 1;
            f.finalize();
            expect("C7-2 FrameInput.reserved[" + std::to_string(k) + "] != 0",
                   miyura_step(I.p, &f.in, &o.out), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
        }
    }
    {
        Model m = hanging_chain(3, 0.1f);
        m.chains[0].reserved0[0] = 1;
        m.finalize();
        expect("C7-2 ChainDesc.reserved0[0] != 0", create_status(&m.cfg), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        m.chains[0].reserved0[1] = 1;
        m.finalize();
        expect("C7-2 ChainDesc.reserved0[1] != 0", create_status(&m.cfg), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        m.chains[0].reserved1 = 1;
        m.finalize();
        expect("C7-2 ChainDesc.reserved1 != 0", create_status(&m.cfg), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    for (int k = 0; k < 3; ++k) {
        Model m = hanging_chain(3, 0.1f);
        m.nodes[0][0].reserved[k] = 1;
        m.finalize();
        expect("C7-2 NodeDesc.reserved[" + std::to_string(k) + "] != 0", create_status(&m.cfg),
               MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    {
        Model m = fixed_model(3);
        Inst I(m);
        Frame f = make_frame(m, 1, 1.0f);
        Output o(total_nodes(m), 0);
        uint32_t subs = 0;
        MiyuraTimeAdvanceInput a = adv_of(f);
        a.reserved0 = 1;
        expect("C7-2 TimeAdvanceInput.reserved0 != 0", miyura_advance_time(I.p, 0.0f, &a, &o.out, &subs),
               MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
        a = adv_of(f);
        a.reserved1 = 1;
        expect("C7-2 TimeAdvanceInput.reserved1 != 0", miyura_advance_time(I.p, 0.0f, &a, &o.out, &subs),
               MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
}

TEST(m8_c7_15_minimum_size_inline_and_arrays) {
    for (uint32_t sz : {36u, 31u, 0u}) {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        m.cfg.time_adapter.struct_size = sz;
        expect("C7-15 time_adapter.struct_size=" + std::to_string(sz), create_status(&m.cfg),
               MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        expect("C7-15 time_adapter.struct_size=32 accepted", create_status(&m.cfg), MIYURA_OK);
    }

    {
        Model m;
        m.add_chain(3, 0.1f);
        m.add_chain(3, 0.1f);
        m.finalize();
        m.chains[1].struct_size = 160;
        expect("C7-15 chains[1].struct_size differs", create_status(&m.cfg), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        Ext arr = ext_arr(m.nodes[0].data(),
                          std::vector<uint32_t>{sizeof(MiyuraNodeDesc) + 8, sizeof(MiyuraNodeDesc)},
                          sizeof(MiyuraNodeDesc) + 8);
        MiyuraChainDesc ch = m.chains[0];
        ch.nodes = cas<MiyuraNodeDesc>(arr);
        MiyuraModelDesc md = m.desc;
        md.chains = &ch;
        MiyuraInstanceConfig c = m.cfg;
        c.model = &md;
        expect("C7-15 nodes[1].struct_size differs", create_status(&c), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }

    {
        Ext e = ext_fill(48, 0xAB);
        const uint32_t sz = 48;
        std::memcpy(e.p(), &sz, sizeof sz);
        expect("C7-15 query_version(struct_size=48)", miyura_query_version(as<MiyuraVersionInfo>(e)), MIYURA_OK);
        const Bytes after = bytes_of(e.p(), 48);
        for (size_t i = 40; i < 48; ++i) CHECK(after[i] == 0xAB);
        const MiyuraVersionInfo* vi = cas<MiyuraVersionInfo>(e);
        CHECK_EQ(vi->abi_major, 1u);
        CHECK_EQ(vi->supported_profile_count, 2u);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Ext e = ext_fill(36, 0xCE);
        const uint32_t sz = 36;
        std::memcpy(e.p(), &sz, sizeof sz);
        expect("C7-15 query_instance_layout(struct_size=36)",
               miyura_query_instance_layout(I.p, as<MiyuraInstanceLayout>(e)), MIYURA_OK);
        const Bytes after = bytes_of(e.p(), 36);
        for (size_t i = 32; i < 36; ++i) CHECK(after[i] == 0xCE);
    }
}

TEST(m8_c7_16_run_mode_and_extension_selection) {
    {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        m.cfg.run_mode = 2;
        expect("C7-16 run_mode == 2", create_status(&m.cfg), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    for (uint32_t mode : {0u, 1u}) {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        m.cfg.run_mode = mode;
        MiyuraInstance* p = nullptr;
        expect("C7-16 create run_mode=" + std::to_string(mode), miyura_create(&m.cfg, &p), MIYURA_OK);
        if (p) {
            Bytes b = snap_state(p);
            CHECK(b.size() >= 0x20);
            CHECK(std::memcmp(b.data(), "SOYOGIST", 8) == 0);
            uint32_t v = 0xFFFFFFFFu;
            std::memcpy(&v, b.data() + 0x1C, sizeof v);
            CHECK_EQ(v, mode);
            miyura_destroy(p);
        }
    }
    struct Sel {
        uint32_t id;
        uint32_t ver;
    };
    for (Sel s : {Sel{ext_unimplemented_id(), 1}, Sel{0, 0}, Sel{7, 3}}) {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        MiyuraExtensionSelection es{};
        es.struct_size = sizeof es;
        es.extension_id = s.id;
        es.version = s.ver;
        m.cfg.extension_count = 1;
        m.cfg.extensions = &es;
        MiyuraInstance* p = kSentinelHandle;
        expect("C7-16/C10-4 extension id=" + std::to_string(s.id), miyura_create(&m.cfg, &p),
               MIYURA_ERR_UNSUPPORTED_VERSION);
        CHECK(p == nullptr);
    }
}

TEST(m8_c7_11_status_codes_triggered) {
    {
        MiyuraVersionInfo vi{};
        vi.struct_size = sizeof vi;
        expect("C7-11 code 0 OK", miyura_query_version(&vi), MIYURA_OK);
    }
    expect("C7-11 code 1 NULL_POINTER", miyura_query_version(nullptr), MIYURA_ERR_NULL_POINTER);
    {
        MiyuraVersionInfo vi{};
        vi.struct_size = 39;
        expect("C7-11 code 2 INVALID_STRUCT_SIZE", miyura_query_version(&vi), MIYURA_ERR_INVALID_STRUCT_SIZE);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        m.cfg.profile_version = 3;
        expect("C7-11 code 3 UNSUPPORTED_VERSION", create_status(&m.cfg), MIYURA_ERR_UNSUPPORTED_VERSION);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        m.finalize();
        m.cfg.run_mode = 2;
        expect("C7-11 code 4 UNKNOWN_FLAG_OR_ENUM", create_status(&m.cfg), MIYURA_ERR_UNKNOWN_FLAG_OR_ENUM);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Frame f = make_frame(m, 2, 1.0f);
        Output o(total_nodes(m), 0);
        expect("C7-11 code 5 INVALID_ARGUMENT", miyura_step(I.p, &f.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Frame f = make_frame(m, 1, -1.0f);
        Output o(total_nodes(m), 0);
        expect("C7-11 code 6 INVALID_DOMAIN", miyura_step(I.p, &f.in, &o.out), MIYURA_ERR_INVALID_DOMAIN);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        m.chains[0].node_count = 1;
        m.finalize();
        expect("C7-11 code 7 DEGENERATE_TOPOLOGY", create_status(&m.cfg), MIYURA_ERR_DEGENERATE_TOPOLOGY);
    }
    {
        Model m;
        m.add_chain(3, 0.1f);
        m.add_chain(3, 0.1f);
        m.chains[1].has_external_parent = 0;
        m.chains[1].parent_ref = MiyuraNodeRef{0, 2, 0, {0, 0, 0}};
        m.chains[1].parent_ref.node_index = 3;
        m.finalize();
        expect("C7-11 code 8 INVALID_TOPOLOGY_REF", create_status(&m.cfg), MIYURA_ERR_INVALID_TOPOLOGY_REF);
    }
    {
        Model m = hanging_chain(513, 0.01f);
        m.finalize();
        expect("C7-11 code 9 LIMIT_EXCEEDED", create_status(&m.cfg), MIYURA_ERR_LIMIT_EXCEEDED);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Output o(total_nodes(m), 0);
        o.out.node_capacity = total_nodes(m) - 1;
        expect("C7-11 code 10 BUFFER_TOO_SMALL", miyura_read_output(I.p, &o.out), MIYURA_ERR_BUFFER_TOO_SMALL);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Bytes b = snap_state(I.p);
        expect("C7-11 code 11 INVALID_STATE_BLOB",
               miyura_load_state(I.p, b.data(), static_cast<uint32_t>(b.size() - 1)),
               MIYURA_ERR_INVALID_STATE_BLOB);
    }
    {
        Model m = hanging_chain(6, 0.1f);
        Inst I(m);
        Frame f = make_frame(m, 1, 1.0f);
        MiyuraWarmupInput w = warm_of(f);
        std::atomic<bool> stop{false};
        std::thread th([&] {
            while (!stop.load()) miyura_warmup(I.p, &w, 10000u, nullptr);
        });
        Output o(total_nodes(m), 0);
        bool seen = false;
        const auto t0 = std::chrono::steady_clock::now();
        while (!seen && std::chrono::steady_clock::now() - t0 < std::chrono::seconds(5)) {
            if (miyura_read_output(I.p, &o.out) == MIYURA_ERR_INSTANCE_IN_USE) seen = true;
        }
        stop.store(true);
        th.join();
        expect(seen ? "C7-11 code 12 INSTANCE_IN_USE" : "C7-11 code 12 INSTANCE_IN_USE not observed in window",
               seen ? MIYURA_ERR_INSTANCE_IN_USE : MIYURA_OK, MIYURA_ERR_INSTANCE_IN_USE);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Frame f = make_frame(m, 1, 1.0f);
        MiyuraInstance* arr[2] = {I.p, I.p};
        MiyuraFrameInput ins[2] = {f.in, f.in};
        Output o0(total_nodes(m), 0), o1(total_nodes(m), 0);
        MiyuraFrameOutput outs[2] = {o0.out, o1.out};
        uint32_t idx = 0;
        expect("C7-11 code 13 DUPLICATE_HANDLE", miyura_step_batch(arr, ins, outs, 2u, &idx),
               MIYURA_ERR_DUPLICATE_HANDLE);
    }
    {
        Model m = hanging_chain(3, 0.1f);
        Inst I(m);
        Frame f = make_frame(m, 1, 1.0f);
        Output o(total_nodes(m), 0);
        const unsigned int saved = _mm_getcsr();
        _mm_setcsr(saved | (1u << 15));
        MiyuraStatus st = miyura_step(I.p, &f.in, &o.out);
        _mm_setcsr(saved);
        expect("C7-11 code 14 INCOMPATIBLE_FP_ENV", st, MIYURA_ERR_INCOMPATIBLE_FP_ENV);
    }
    {
        Model m = fixed_model(3);
        Inst I(m);
        Frame f = make_frame(m, 1, 1.0f);
        MiyuraTimeAdvanceInput a = adv_of(f);
        Output o(total_nodes(m), 0);
        uint32_t subs = 0;
        expect("C7-11 code 15 NON_FINITE_COMPUTATION",
               miyura_advance_time(I.p, FLT_MAX, &a, &o.out, &subs), MIYURA_ERR_NON_FINITE_COMPUTATION);
    }
}

TEST(m8_c7_20_failure_outputs_untouched) {
    Model m = hanging_chain(4, 0.1f);
    Inst I(m);
    Frame f = make_frame(m, 1, 1.0f);

    {
        Ext e = ext_fill(40, 0x5A);
        const uint32_t sz = 39;
        std::memcpy(e.p(), &sz, sizeof sz);
        const Bytes before = bytes_of(e.p(), 40);
        expect("C7-20 query_version fail", miyura_query_version(as<MiyuraVersionInfo>(e)),
               MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK(bytes_of(e.p(), 40) == before);
    }
    {
        Ext e = ext_fill(32, 0xC3);
        const uint32_t sz = 31;
        std::memcpy(e.p(), &sz, sizeof sz);
        const Bytes before = bytes_of(e.p(), 32);
        expect("C7-20 query_instance_layout fail", miyura_query_instance_layout(I.p, as<MiyuraInstanceLayout>(e)),
               MIYURA_ERR_INVALID_STRUCT_SIZE);
        CHECK(bytes_of(e.p(), 32) == before);
    }
    {
        uint8_t dig[32];
        std::memset(dig, 0x77, sizeof dig);
        const Bytes before = bytes_of(dig, sizeof dig);
        expect("C7-20 compute_model_digest unsupported", miyura_compute_model_digest(&m.desc, 3u, dig),
               MIYURA_ERR_UNSUPPORTED_VERSION);
        CHECK(bytes_of(dig, sizeof dig) == before);

        Model x = hanging_chain(3, 0.1f);
        x.nodes[0][0].weight = tfw::ffrom(0x7fc00000u);
        x.finalize();
        expect("C7-20 compute_model_digest NaN", miyura_compute_model_digest(&x.desc, 1u, dig),
               MIYURA_ERR_INVALID_DOMAIN);
        CHECK(bytes_of(dig, sizeof dig) == before);
    }
    {
        Model x = hanging_chain(3, 0.1f);
        x.finalize();
        x.cfg.profile_version = 3;
        MiyuraInstance* p = kSentinelHandle;
        expect("C7-20 create fail", miyura_create(&x.cfg, &p), MIYURA_ERR_UNSUPPORTED_VERSION);
        CHECK(p == nullptr);
    }
    {
        Output o(total_nodes(m), 0);
        o.fill(0x3C);
        const Bytes before = o.bytes();
        MiyuraWarmupInput w = warm_of(f);
        expect("C7-20 warmup fail", miyura_warmup(I.p, &w, 10001u, &o.out), MIYURA_ERR_LIMIT_EXCEEDED);
        CHECK(o.bytes() == before);
    }
    {
        int32_t before_rounds = 0;
        expect("C7-20 get_deferred baseline", miyura_get_deferred_warmup(I.p, &before_rounds), MIYURA_OK);
        expect("C7-20 set_deferred fail", miyura_set_deferred_warmup(I.p, 10001), MIYURA_ERR_LIMIT_EXCEEDED);
        int32_t r = 0x6161;
        expect("C7-20 get_deferred after failed set", miyura_get_deferred_warmup(I.p, &r), MIYURA_OK);
        CHECK(r == before_rounds);
        int32_t s = 0x7171;
        expect("C7-20 get_deferred NULL instance", miyura_get_deferred_warmup(nullptr, &s),
               MIYURA_ERR_NULL_POINTER);
        CHECK(s == 0x7171);
    }
    {
        Output o(total_nodes(m), 0);
        o.fill(0x4D);
        const Bytes before_out = o.bytes();
        const Bytes before_state = snap_state(I.p);
        Frame bad = make_frame(m, 5, 1.0f);
        expect("C7-20 step fail", miyura_step(I.p, &bad.in, &o.out), MIYURA_ERR_INVALID_ARGUMENT);
        CHECK(o.bytes() == before_out);
        CHECK(snap_state(I.p) == before_state);
    }
    {
        Model x = hanging_chain(4, 0.1f);
        Inst A(x);
        Inst B(x);
        Frame g = make_frame(x, 1, 1.0f);
        MiyuraInstance* arr[4] = {A.p, B.p, A.p, B.p};
        MiyuraFrameInput ins[4] = {g.in, g.in, g.in, g.in};
        std::vector<Output> os;
        os.reserve(4);
        for (int i = 0; i < 4; ++i) {
            os.emplace_back(total_nodes(x), 0);
            os.back().fill(0x5E);
        }
        MiyuraFrameOutput outs[4] = {os[0].out, os[1].out, os[2].out, os[3].out};
        const Bytes before_a = snap_state(A.p);
        const Bytes before_b = snap_state(B.p);
        uint32_t idx = 0;
        expect("C7-20 step_batch duplicate", miyura_step_batch(arr, ins, outs, 4u, &idx),
               MIYURA_ERR_DUPLICATE_HANDLE);
        CHECK_EQ(idx, 2u);
        for (auto& o : os) CHECK(o.bytes() == Bytes(o.bytes().size(), 0x5E));
        CHECK(snap_state(A.p) == before_a);
        CHECK(snap_state(B.p) == before_b);
    }
    {
        Model x = hanging_chain(4, 0.1f);
        Inst A(x);
        Inst B(x);
        Frame g0 = make_frame(x, 1, 1.0f);
        Frame g1 = make_frame(x, 1, tfw::ffrom(0x7fc00000u));
        MiyuraInstance* arr[2] = {A.p, B.p};
        MiyuraFrameInput ins[2] = {g0.in, g1.in};
        std::vector<Output> os;
        os.reserve(2);
        for (int i = 0; i < 2; ++i) {
            os.emplace_back(total_nodes(x), 0);
            os.back().fill(0x6B);
        }
        MiyuraFrameOutput outs[2] = {os[0].out, os[1].out};
        const Bytes before_a = snap_state(A.p);
        uint32_t idx = 0;
        expect("C7-20 step_batch NaN", miyura_step_batch(arr, ins, outs, 2u, &idx), MIYURA_ERR_INVALID_DOMAIN);
        CHECK_EQ(idx, 1u);
        for (auto& o : os) CHECK(o.bytes() == Bytes(o.bytes().size(), 0x6B));
        CHECK(snap_state(A.p) == before_a);
    }
    {
        Output o(total_nodes(m), 0);
        o.fill(0x7C);
        const Bytes before = o.bytes();
        o.out.node_capacity = total_nodes(m) - 1;
        expect("C7-20 read_output fail", miyura_read_output(I.p, &o.out), MIYURA_ERR_BUFFER_TOO_SMALL);
        Bytes after = o.bytes();
        CHECK(std::memcmp(after.data(), before.data(), before.size()) == 0);
    }
    {
        uint32_t n = 0xCAFEBABEu;
        expect("C7-20 query_state_size fail", miyura_query_state_size(nullptr, &n), MIYURA_ERR_NULL_POINTER);
        CHECK(n == 0xCAFEBABEu);
    }
    {
        uint32_t n = 0;
        miyura_query_state_size(I.p, &n);
        Bytes buf(n, 0x8D);
        expect("C7-20 save_state fail", miyura_save_state(I.p, buf.data(), n - 1), MIYURA_ERR_BUFFER_TOO_SMALL);
        CHECK(buf == Bytes(n, 0x8D));
    }
    {
        Bytes good = snap_state(I.p);
        Bytes bad = good;
        bad.resize(bad.size() - 1);
        const Bytes before = snap_state(I.p);
        expect("C7-20 load_state fail", miyura_load_state(I.p, bad.data(), static_cast<uint32_t>(bad.size())),
               MIYURA_ERR_INVALID_STATE_BLOB);
        CHECK(snap_state(I.p) == before);
    }
    {
        uint8_t eq = 0x9A;
        expect("C7-20 compare_state fail", miyura_compare_state(I.p, nullptr, &eq), MIYURA_ERR_NULL_POINTER);
        CHECK(eq == 0x9A);
    }
    {
        Model fm = fixed_model(4);
        Inst F(fm);
        Frame g = make_frame(fm, 1, 1.0f);
        MiyuraTimeAdvanceInput a = adv_of(g);
        Output o(total_nodes(fm), 0);
        o.fill(0x2F);
        const Bytes before_out = o.bytes();
        uint32_t subs = 0xFEEDF00Du;
        const Bytes before_state = snap_state(F.p);
        expect("C7-20 advance_time negative delta", miyura_advance_time(F.p, -1.0f, &a, &o.out, &subs),
               MIYURA_ERR_INVALID_DOMAIN);
        CHECK(o.bytes() == before_out);
        CHECK(subs == 0xFEEDF00Du);
        CHECK(snap_state(F.p) == before_state);
        expect("C7-20 advance_time non-finite", miyura_advance_time(F.p, FLT_MAX, &a, &o.out, &subs),
               MIYURA_ERR_NON_FINITE_COMPUTATION);
        CHECK(o.bytes() == before_out);
        CHECK(subs == 0xFEEDF00Du);
        CHECK(snap_state(F.p) == before_state);
    }
}

TEST(m8_c9_4_skip_recovery_continuity) {
    Model m = hanging_chain(4, 0.1f);
    Inst A(m);
    Inst B(m);
    const uint32_t n = total_nodes(m);

    for (uint64_t i = 1; i <= 3; ++i) {
        Frame f = make_frame(m, i, 1.0f);
        Output oa(n, 0), ob(n, 0);
        expect("C9-4 warm-up step A", miyura_step(A.p, &f.in, &oa.out), MIYURA_OK);
        expect("C9-4 warm-up step B", miyura_step(B.p, &f.in, &ob.out), MIYURA_OK);
        CHECK(oa.bytes() == ob.bytes());
    }
    const Bytes state_before_skip = snap_state(A.p);
    const Bytes out_before_skip = snap_output(A.p, m);

    for (int k = 0; k < 5; ++k) {
        Frame f = make_frame(m, 999 + static_cast<uint64_t>(k), 1.0f);
        f.in.skip = 1;
        f.finalize();
        Output o(n, 0);
        o.fill(0x13);
        expect("C9-4 skip frame " + std::to_string(k), miyura_step(A.p, &f.in, &o.out), MIYURA_OK);
        CHECK(o.bytes() == out_before_skip);
    }
    CHECK(snap_state(A.p) == state_before_skip);

    for (uint64_t i = 4; i <= 6; ++i) {
        Frame f = make_frame(m, i, 1.0f);
        Output oa(n, 0), ob(n, 0);
        expect("C9-4 resume step A frame " + std::to_string(i), miyura_step(A.p, &f.in, &oa.out), MIYURA_OK);
        expect("C9-4 resume step B frame " + std::to_string(i), miyura_step(B.p, &f.in, &ob.out), MIYURA_OK);
        CHECK(oa.bytes() == ob.bytes());
    }
    CHECK(snap_state(A.p) == snap_state(B.p));
}

TEST(m8_c10_1_extensions_off_equivalence) {
    Model m;
    m.add_chain(4, 0.1f);
    m.add_chain(3, 0.12f);
    m.cfg.extension_count = 0;
    m.cfg.extensions = nullptr;
    m.finalize();
    Inst A(m);
    Inst B(m);
    const uint32_t n = total_nodes(m);
    for (uint64_t i = 1; i <= 8; ++i) {
        Frame f = make_frame(m, i, 1.0f);
        f.in.role_wind = MiyuraVec3{0.1f * static_cast<float>(i), 0.0f, 0.05f};
        f.finalize();
        Output oa(n, 0), ob(n, 0);
        expect("C10-1 step A", miyura_step(A.p, &f.in, &oa.out), MIYURA_OK);
        expect("C10-1 step B", miyura_step(B.p, &f.in, &ob.out), MIYURA_OK);
        CHECK(oa.bytes() == ob.bytes());
    }
    uint8_t eq = 0;
    expect("C10-1 compare_state", miyura_compare_state(A.p, B.p, &eq), MIYURA_OK);
    CHECK_EQ(eq, 1);
    CHECK(snap_state(A.p) == snap_state(B.p));
}

TFW_MAIN()
