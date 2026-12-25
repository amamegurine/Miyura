// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <string>
#include <vector>

#include "miyura/miyura.h"
#include "miyura_rig/miyura_rig.h"
#include "r4_alloc.h"
#include "rig_human_synth.h"

namespace {

using Clock = std::chrono::steady_clock;
constexpr uint32_t kFrames = 300;
constexpr uint32_t kWarm = 30;

struct Result {
    const char* name = "composite_twintail_skirt_4zone_ccd";
    double median_ms = 0.0, p95_ms = 0.0, max_ms = 0.0;
    uint32_t active_particles = 0, active_colliders = 0;
    size_t alloc_count_step = 0;
    bool ok = false;
    std::string why;
};

double percentile(std::vector<double> v, double q) {
    std::sort(v.begin(), v.end());
    const size_t i = static_cast<size_t>(q * static_cast<double>(v.size() - 1) + 0.5);
    return v[i];
}

// Deterministic hip sway: a triangle wave on x plus a slower one on z; no CRT transcendentals needed.
float tri(uint32_t f, uint32_t period, float amp) {
    const uint32_t k = f % period;
    const float u = static_cast<float>(k) / static_cast<float>(period);
    const float w = u < 0.5f ? u * 2.0f : 2.0f - u * 2.0f;
    return amp * (w * 2.0f - 1.0f);
}

void make_frame(const std::vector<float>& rest, uint32_t f, std::vector<float>& out) {
    out = rest;
    const float dx = tri(f, 90, 0.20f), dz = tri(f, 140, 0.12f);
    for (size_t b = 0; b * 16 < out.size(); ++b) {
        out[b * 16 + 3] += dx;
        out[b * 16 + 11] += dz;
    }
}

Result run_composite() {
    Result r;
    hs::HumanOptions o;  // defaults: 9-bone twin tails (10 nodes), 5-bone ribbons (6 nodes), 12 x 5 skirt
    hs::Harness h;
    if (!h.build(hs::make_human(o)) || !h.make_session()) {
        r.why = "build/session failed";
        return r;
    }
    MiyuraRigModelCounts mc{};
    mc.struct_size = sizeof mc;
    miyura_rig_query_model_counts(h.ctx, &mc);
    uint32_t np = 0, ne = 0;
    miyura_rig_session_get_cloth_debug_mesh(h.sess, 0, nullptr, 0, &np, nullptr, 0, &ne);
    r.active_colliders = mc.collider_count;
    r.active_particles = mc.total_chain_nodes + np;
    if (mc.collider_count != 18u || mc.chain_count != 4u || mc.sheet_count != 1u || np != 120u || mc.total_chain_nodes != 32u) {
        r.why = "scene does not match the composite specification";
        return r;
    }

    const std::vector<float> rest = h.human.rig.pose();
    const uint32_t nout = h.output_count();
    std::vector<float> in, q(static_cast<size_t>(nout) * 4u), p(static_cast<size_t>(nout) * 3u);
    MiyuraRigStepOptions so;
    miyura_rig_step_options_default(&so);

    std::vector<float> all_in;
    std::vector<float> online_q, online_p;
    std::vector<MiyuraRigStepOptions> opts(kFrames);
    std::vector<double> ms;
    ms.reserve(kFrames);
    online_q.reserve(static_cast<size_t>(kFrames) * q.size());
    online_p.reserve(static_cast<size_t>(kFrames) * p.size());
    all_in.reserve(static_cast<size_t>(kFrames) * rest.size());

    // warm the caches and the allocator once, outside the measured path
    make_frame(rest, 0, in);
    so.flags = MIYURA_RIG_STEP_FLAG_RESET_STATE;
    for (uint32_t w = 0; w < kWarm; ++w) {
        if (miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err) != MIYURA_RIG_OK) {
            r.why = "warm-up step failed";
            return r;
        }
        so.flags = 0u;
    }

    // measured run: a fresh reset, then 300 frames
    for (uint32_t f = 0; f < kFrames; ++f) {
        make_frame(rest, f, in);
        all_in.insert(all_in.end(), in.begin(), in.end());
        so = MiyuraRigStepOptions{};
        miyura_rig_step_options_default(&so);
        so.flags = f == 0 ? MIYURA_RIG_STEP_FLAG_RESET_STATE : 0u;
        so.frame_index = f;
        so.sim_time_seconds = static_cast<double>(f) / 60.0;
        so.wind_flags = MIYURA_RIG_WIND_FLAG_ENABLED | MIYURA_RIG_WIND_FLAG_GUST;
        so.wind_velocity_mps[2] = 1.5f;
        so.gust_amplitude_mps = 1.0f;
        so.gust_freq_hz = 0.6f;
        opts[f] = so;
        MiyuraRigStatus st;
        size_t allocs;
        const auto t0 = Clock::now();
        {
            AllocScope scope;
            st = miyura_rig_session_step_online(h.sess, in.data(), nullptr, &so, q.data(), p.data(), &h.err);
            allocs = scope.count();
        }
        const auto t1 = Clock::now();
        if (st != MIYURA_RIG_OK) {
            r.why = "online step failed";
            return r;
        }
        r.alloc_count_step += allocs;
        ms.push_back(std::chrono::duration<double, std::milli>(t1 - t0).count());
        online_q.insert(online_q.end(), q.begin(), q.end());
        online_p.insert(online_p.end(), p.begin(), p.end());
    }
    r.median_ms = percentile(ms, 0.5);
    r.p95_ms = percentile(ms, 0.95);
    r.max_ms = *std::max_element(ms.begin(), ms.end());

    // offline consistency: the bake uses the same step, so the rows must match bit for bit
    MiyuraRigSession* b = nullptr;
    if (miyura_rig_session_create(h.ctx, nullptr, &b, &h.err) != MIYURA_RIG_OK) {
        r.why = "second session failed";
        return r;
    }
    std::vector<float> bq(online_q.size()), bp(online_p.size());
    const MiyuraRigStatus bs =
        miyura_rig_session_bake_offline(b, all_in.data(), nullptr, opts.data(), kFrames, bq.data(), bp.data(), &h.err);
    miyura_rig_session_destroy(b);
    if (bs != MIYURA_RIG_OK) {
        r.why = "bake failed";
        return r;
    }
    if (std::memcmp(bq.data(), online_q.data(), bq.size() * sizeof(float)) != 0 ||
        std::memcmp(bp.data(), online_p.data(), bp.size() * sizeof(float)) != 0) {
        r.why = "offline bake differs from online";
        return r;
    }
    r.ok = r.alloc_count_step == 0u;
    if (!r.ok) r.why = "step path allocated";
    return r;
}

}  // namespace

int main(int argc, char** argv) {
    const char* json_out = nullptr;
    for (int i = 1; i < argc; ++i)
        if (!std::strcmp(argv[i], "--json-out") && i + 1 < argc) json_out = argv[++i];

    const Result r = run_composite();
    std::printf("%s: median=%.4f ms p95=%.4f ms max=%.4f ms particles=%u colliders=%u allocs=%zu ok=%d%s%s\n", r.name, r.median_ms,
                r.p95_ms, r.max_ms, r.active_particles, r.active_colliders, r.alloc_count_step, r.ok ? 1 : 0, r.why.empty() ? "" : " : ",
                r.why.c_str());

    if (json_out) {
        char buf[1024];
        std::snprintf(buf, sizeof buf,
                      "{\n  \"scenarios\": [\n    {\n"
                      "      \"scenario\": \"%s\",\n"
                      "      \"online_median_ms\": %.6f,\n"
                      "      \"online_p95_ms\": %.6f,\n"
                      "      \"online_max_ms\": %.6f,\n"
                      "      \"active_particles\": %u,\n"
                      "      \"active_colliders\": %u,\n"
                      "      \"alloc_count_step\": %zu,\n"
                      "      \"ok\": %s\n"
                      "    }\n  ]\n}\n",
                      r.name, r.median_ms, r.p95_ms, r.max_ms, r.active_particles, r.active_colliders, r.alloc_count_step,
                      r.ok ? "true" : "false");
        std::ofstream ofs(json_out, std::ios::binary);
        if (!ofs) {
            std::fprintf(stderr, "cannot write %s\n", json_out);
            return 2;
        }
        ofs << buf;
    }
    return r.ok ? 0 : 1;
}
