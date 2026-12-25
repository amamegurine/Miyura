// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include "v1_fixture.h"

#include <cstring>
#include <map>
#include <memory>
#include <utility>

#include "miyura/miyura.h"
#include "test_util.h"

namespace {

struct Fixture {
    tu::Model m;
    std::vector<MiyuraChainDescEx> ex;
    MiyuraModelDesc desc{};
    MiyuraInstanceConfig cfg{};
};

std::map<std::pair<uint32_t, uint32_t>, std::unique_ptr<Fixture>>& fixtures() {
    static std::map<std::pair<uint32_t, uint32_t>, std::unique_ptr<Fixture>> f;
    return f;
}

Fixture* make(uint32_t profile, uint32_t run_mode) {
    std::unique_ptr<Fixture> f(new Fixture);
    f->m = tu::hanging_chain(5, 0.1f);
    f->m.add_chain(3, 0.1f);
    f->m.finalize();
    f->ex.resize(f->m.chains.size());
    for (size_t c = 0; c < f->ex.size(); ++c) {
        std::memset(&f->ex[c], 0, sizeof f->ex[c]);
        f->ex[c].base = f->m.chains[c];
        f->ex[c].base.struct_size = sizeof(MiyuraChainDescEx);
        f->ex[c].retention_k = profile == MIYURA_PROFILE_VERSION_2 ? 160u : 0u;
    }
    f->desc = f->m.desc;
    f->desc.chains = reinterpret_cast<const MiyuraChainDesc*>(f->ex.data());
    f->cfg = f->m.cfg;
    f->cfg.model = &f->desc;
    f->cfg.profile_version = profile;
    f->cfg.run_mode = run_mode;
    Fixture* p = f.get();
    fixtures()[{profile, run_mode}] = std::move(f);
    return p;
}

}

const MiyuraV1InstanceConfig* v1_fixture_config(uint32_t profile_version, uint32_t run_mode) {
    return &make(profile_version, run_mode)->cfg;
}

MiyuraV1Status v1_fixture_step(MiyuraInstance* inst, uint32_t profile_version, uint32_t run_mode, uint64_t idx,
                               std::vector<uint8_t>* out_bytes) {
    auto it = fixtures().find({profile_version, run_mode});
    Fixture* f = it == fixtures().end() ? make(profile_version, run_mode) : it->second.get();
    tu::Frame fr = tu::make_frame(f->m, idx, 1.0f);
    fr.parents[0] = tu::mat_rot_z(0.05 * static_cast<double>(idx), 0.01f * static_cast<float>(idx), 1.0f, 0.0f);
    fr.finalize();
    tu::Output o(tu::total_nodes(f->m), tu::total_terminals(f->m));
    o.fill(0xAB);
    const MiyuraStatus st = miyura_step(inst, &fr.in, &o.out);
    if (out_bytes) *out_bytes = o.bytes();
    return st;
}
