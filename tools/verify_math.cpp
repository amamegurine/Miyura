// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 数学函数一次性验证工具（不进 ctest，运行时间较长）。
//   verify_math sqrt                 穷举全部 2^32 输入，对照 (float)sqrt((double)x)
//                                    （binary64 平方根再舍入到 binary32 对 binary32 输入是正确舍入）
//   verify_math trig <hard.txt>      穷举全部有限输入：最终结果 == 双双精度慢速路径结果；
//                                    快速路径不安全的输入写入 hard.txt，供 mpmath 生成黄金值
//   verify_math atan2 <n> <hard.txt> 随机 n 组输入做同样核对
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

int main(int argc, char** argv) {
    if (argc < 2) return 2;
    const char* mode = argv[1];
    std::mutex mu;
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
        FILE* hard = std::fopen(argv[2], "w");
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
        FILE* hard = std::fopen(argv[3], "w");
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
                    // 一半样本限制指数差，覆盖接近对角线与常规比值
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
