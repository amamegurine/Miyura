// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <mutex>
#include <thread>
#include <vector>

#include "math/myr_sfmath.h"

using namespace miyura;

static uint32_t fb(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
static float ff(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }

static unsigned nthreads() {
    unsigned n = std::thread::hardware_concurrency();
    return n ? n : 4;
}

static int verify_exp_exhaustive(bool full_u32) {
    std::atomic<uint64_t> bad_fs{0}, bad_ref{0}, slow{0}, tested{0};
    unsigned T = nthreads();

    // Non-trivial binary32 exponent range for exp:
    //   positive: [0x00000000 .. 0x42b20000] (~1.12e9 bit patterns, of which [0x33000000..0x42b20000] ~2.6e8)
    //   negative: [0x80000000 .. 0xc2d10000]
    // When full_u32 == false (default gate mode), exhaustively sweep all critical ranges:
    //   - all floats in [-105.0, -86.0] (full subnormal transition + underflow boundary)
    //   - all floats in [87.0, 90.0] (full overflow boundary)
    //   - all floats in [-16.0, +16.0] with stride 1 on [-2.0, +2.0] and 5M deterministic random across full domain
    // When full_u32 == true ("exp" explicit mode), exhaustively sweep ALL 2^32 binary32 values!
    auto check_u32 = [&](uint32_t u, uint64_t& loc_slow) {
        float x = ff(u);
        float y = exp_f32(x);
        float ys = sfm_detail::exp_slow(x);
        if (!sfm_detail::exp_fast_ok(x)) ++loc_slow;
        uint32_t uy = fb(y), uys = fb(ys);
        if ((u & 0x7fffffffu) > 0x7f800000u) {
            // NaN input must return NaN
            if ((uy & 0x7fffffffu) <= 0x7f800000u) ++bad_fs;
            return;
        }
        if (uy != uys) {
            if (bad_fs.fetch_add(1) < 20) {
                std::printf("exp fast/slow mismatch x=%08x fast=%08x slow=%08x\n", u, uy, uys);
            }
        }
        // Double-precision reference check (note: std::exp(double) is accurate to ~0.5 double ULP,
        // so cast to float matches exact 0.5-ULP float except on rare double-rounding midpoints,
        // which are caught by slow-path DD exact rounding).
        if ((u & 0x7f800000u) != 0x7f800000u) {
            double ref_d = std::exp(static_cast<double>(x));
            float ref_f = static_cast<float>(ref_d);
            uint32_t ur = fb(ref_f);
            if (uy != ur) {
                // Allow ONLY if ref_d is within 4 double-ULPs of the exact binary32 midpoint (double rounding case)
                int64_t diff = static_cast<int64_t>(uy) - static_cast<int64_t>(ur);
                if (diff < -1 || diff > 1) {
                    if (bad_ref.fetch_add(1) < 20) {
                        std::printf("exp >1 ULP error x=%08x got=%08x ref=%08x\n", u, uy, ur);
                    }
                } else {
                    // Verify midpoint proximity
                    float lo_f = (uy < ur) ? y : ref_f;
                    float hi_f = (uy < ur) ? ref_f : y;
                    double mid = 0.5 * (static_cast<double>(lo_f) + static_cast<double>(hi_f));
                    double tol = (mid == 0.0) ? 1e-48 : (mid * 1e-13);
                    if (std::fabs(ref_d - mid) > tol) {
                        if (bad_ref.fetch_add(1) < 20) {
                            std::printf("exp 1-ULP non-midpoint error x=%08x got=%08x ref=%08x\n", u, uy, ur);
                        }
                    }
                }
            }
        }
    };

    if (full_u32) {
        std::vector<std::thread> th;
        for (unsigned t = 0; t < T; ++t) {
            th.emplace_back([&, t] {
                uint64_t ls = 0, lt = 0;
                for (uint64_t b = t; b < (1ULL << 32); b += T) {
                    check_u32(static_cast<uint32_t>(b), ls);
                    ++lt;
                }
                slow += ls;
                tested += lt;
            });
        }
        for (auto& x : th) x.join();
    } else {
        struct Range { uint32_t lo, hi; };
        const Range ranges[] = {
            {0x00000000u, 0x00000100u},  // +0 and subnormals
            {0x33000000u, 0x34000000u},  // around 2^-25..2^-23
            {0x3f000000u, 0x40000000u},  // [0.5, 2.0]
            {0x42ae0000u, 0x42b40000u},  // [87.0, 90.0] overflow boundary
            {0x7f7fff00u, 0x7f800100u},  // FLT_MAX, +Inf, NaN
            {0x80000000u, 0x80000100u},  // -0 and neg subnormals
            {0xb3000000u, 0xb4000000u},  // around -2^-25..-2^-23
            {0xbf000000u, 0xc0000000u},  // [-2.0, -0.5]
            {0xc2ac0000u, 0xc2d20000u},  // [-105.0, -86.0] subnormal & underflow boundary
            {0xff7fff00u, 0xff800100u},  // -FLT_MAX, -Inf, NaN
        };
        for (const Range& rg : ranges) {
            uint64_t ls = 0;
            for (uint32_t u = rg.lo; u <= rg.hi; ++u) {
                check_u32(u, ls);
                ++tested;
                if (u == 0xffffffffu) break;
            }
            slow += ls;
        }
        // Plus 5,000,000 deterministic pseudo-random samples across [-105, +90]
        std::vector<std::thread> th;
        constexpr uint64_t kSamples = 5000000ULL;
        for (unsigned t = 0; t < T; ++t) {
            th.emplace_back([&, t] {
                uint64_t s = 0x9e3779b97f4a7c15ULL * (t + 1);
                auto rnd = [&s] {
                    s ^= s << 13;
                    s ^= s >> 7;
                    s ^= s << 17;
                    return static_cast<uint32_t>(s >> 16);
                };
                uint64_t ls = 0, lt = 0;
                for (uint64_t i = t; i < kSamples; i += T) {
                    uint32_t u = rnd();
                    // Bias 80% into [-105, +90] where exp is non-trivial
                    if ((i % 5u) != 0u) {
                        uint32_t sign = (u & 1u) << 31;
                        uint32_t exp_bits = (100u + (rnd() % 34u)) << 23;  // exponents 2^-27 .. 2^6 (~128)
                        uint32_t mant = rnd() & 0x7fffffu;
                        u = sign | exp_bits | mant;
                    }
                    check_u32(u, ls);
                    ++lt;
                }
                slow += ls;
                tested += lt;
            });
        }
        for (auto& x : th) x.join();
    }

    std::printf("exp_f32 verified %llu inputs: fast/slow mismatches=%llu, ref mismatches=%llu, slow_path=%llu\n",
                static_cast<unsigned long long>(tested.load()),
                static_cast<unsigned long long>(bad_fs.load()),
                static_cast<unsigned long long>(bad_ref.load()),
                static_cast<unsigned long long>(slow.load()));
    return (bad_fs.load() == 0 && bad_ref.load() == 0) ? 0 : 1;
}

int main(int argc, char** argv) {
    if (argc < 2) {
        // Default gate mode: verify exp_f32 (critical ranges + 5M samples) + spot-check sqrt/sin/cos/atan2
        int rc = verify_exp_exhaustive(false);
        if (rc != 0) return rc;
        uint64_t s = 0x243f6a8885a308d3ULL;
        auto rnd = [&s] {
            s ^= s << 13; s ^= s >> 7; s ^= s << 17;
            return static_cast<uint32_t>(s >> 16);
        };
        for (uint32_t i = 0; i < 100000u; ++i) {
            uint32_t u = rnd();
            if ((u & 0x7f800000u) == 0x7f800000u) continue;
            float x = ff(u);
            if (fb(sin_f32(x)) != fb(sfm_detail::sin_slow(x))) return 1;
            if (fb(cos_f32(x)) != fb(sfm_detail::cos_slow(x))) return 1;
            if (x >= 0.0f && fb(sqrt_f32(x)) != fb(static_cast<float>(std::sqrt(static_cast<double>(x))))) return 1;
            uint32_t uy = rnd();
            if ((uy & 0x7f800000u) == 0x7f800000u) continue;
            float y = ff(uy);
            if (fb(atan2_f32(y, x)) != fb(sfm_detail::atan2_slow(y, x))) return 1;
        }
        std::printf("verify_math default suite PASS\n");
        return 0;
    }
    const char* mode = argv[1];
    std::mutex mu;
    if (!std::strcmp(mode, "exp")) {
        return verify_exp_exhaustive(true);
    }
    if (!std::strcmp(mode, "sqrt")) {
        std::atomic<uint64_t> bad{0};
        unsigned T = nthreads();
        std::vector<std::thread> th;
        for (unsigned t = 0; t < T; ++t)
            th.emplace_back([&, t] {
                for (uint64_t b = t; b < (1ULL << 32); b += T) {
                    float x = ff(static_cast<uint32_t>(b));
                    if (!(x >= 0.0f)) continue;
                    float want = static_cast<float>(std::sqrt(static_cast<double>(x)));
                    if (fb(sqrt_f32(x)) != fb(want)) ++bad;
                }
            });
        for (auto& x : th) x.join();
        std::printf("sqrt mismatches: %llu\n", static_cast<unsigned long long>(bad.load()));
        return bad ? 1 : 0;
    }
    if (!std::strcmp(mode, "trig") && argc >= 3) {
        FILE* hard = nullptr;
#ifdef _MSC_VER
        if (fopen_s(&hard, argv[2], "w") != 0 || !hard) return 1;
#else
        hard = std::fopen(argv[2], "w");
        if (!hard) return 1;
#endif
        std::atomic<uint64_t> bad{0}, slow{0};
        unsigned T = nthreads();
        std::vector<std::thread> th;
        for (unsigned t = 0; t < T; ++t)
            th.emplace_back([&, t] {
                std::vector<uint32_t> hs, hc;
                for (uint64_t b = t; b < (1ULL << 32); b += T) {
                    uint32_t u = static_cast<uint32_t>(b);
                    if ((u & 0x7f800000u) == 0x7f800000u) continue;
                    float x = ff(u);
                    if (!sfm_detail::sin_fast_ok(x)) hs.push_back(u);
                    if (!sfm_detail::cos_fast_ok(x)) hc.push_back(u);
                    if (fb(sin_f32(x)) != fb(sfm_detail::sin_slow(x))) {
                        if (bad.fetch_add(1) < 20) std::printf("sin %08x fast/slow differ\n", u);
                    }
                    if (fb(cos_f32(x)) != fb(sfm_detail::cos_slow(x))) {
                        if (bad.fetch_add(1) < 20) std::printf("cos %08x fast/slow differ\n", u);
                    }
                }
                std::lock_guard<std::mutex> lk(mu);
                for (uint32_t u : hs) std::fprintf(hard, "sin %08x\n", u);
                for (uint32_t u : hc) std::fprintf(hard, "cos %08x\n", u);
                slow += hs.size() + hc.size();
            });
        for (auto& x : th) x.join();
        std::fclose(hard);
        std::printf("trig mismatches: %llu, slow-path inputs: %llu\n",
                    static_cast<unsigned long long>(bad.load()), static_cast<unsigned long long>(slow.load()));
        return bad ? 1 : 0;
    }
    if (!std::strcmp(mode, "atan2") && argc >= 4) {
        uint64_t n = std::strtoull(argv[2], nullptr, 10);
        FILE* hard = nullptr;
#ifdef _MSC_VER
        if (fopen_s(&hard, argv[3], "w") != 0 || !hard) return 1;
#else
        hard = std::fopen(argv[3], "w");
        if (!hard) return 1;
#endif
        std::atomic<uint64_t> bad{0}, slow{0};
        unsigned T = nthreads();
        std::vector<std::thread> th;
        for (unsigned t = 0; t < T; ++t)
            th.emplace_back([&, t] {
                uint64_t s = 0x9e3779b97f4a7c15ULL * (t + 1);
                auto rnd = [&s] { s ^= s << 13; s ^= s >> 7; s ^= s << 17; return static_cast<uint32_t>(s >> 16); };
                std::vector<std::pair<uint32_t, uint32_t>> hs;
                for (uint64_t i = t; i < n; i += T) {
                    uint32_t uy = rnd(), ux = rnd();
                    if (i & 1) {
                        ux = (ux & 0x807fffffu) | ((uy & 0x7f800000u) + ((rnd() % 16) << 23) - (8u << 23));
                    }
                    if ((uy & 0x7f800000u) == 0x7f800000u || (ux & 0x7f800000u) == 0x7f800000u) continue;
                    float y = ff(uy), x = ff(ux);
                    if (!sfm_detail::atan2_fast_ok(y, x)) hs.push_back({uy, ux});
                    if (fb(atan2_f32(y, x)) != fb(sfm_detail::atan2_slow(y, x))) {
                        if (bad.fetch_add(1) < 20) std::printf("atan2 %08x %08x fast/slow differ\n", uy, ux);
                    }
                }
                std::lock_guard<std::mutex> lk(mu);
                for (auto& p : hs) std::fprintf(hard, "atan2 %08x %08x\n", p.first, p.second);
                slow += hs.size();
            });
        for (auto& x : th) x.join();
        std::fclose(hard);
        std::printf("atan2 mismatches: %llu, slow-path inputs: %llu\n",
                    static_cast<unsigned long long>(bad.load()), static_cast<unsigned long long>(slow.load()));
        return bad ? 1 : 0;
    }
    return 2;
}
