// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 测试底座：最小测试框架、逐位比较工具、“同一输入跑两遍逐位相同”工具。
#pragma once

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <functional>
#include <string>
#include <vector>

namespace tfw {

struct TestCase {
    const char* name;
    void (*fn)();
};

inline std::vector<TestCase>& registry() {
    static std::vector<TestCase> r;
    return r;
}
inline int& failures() {
    static int f = 0;
    return f;
}
inline int& checks() {
    static int c = 0;
    return c;
}

struct Registrar {
    Registrar(const char* n, void (*f)()) { registry().push_back({n, f}); }
};

inline void report_fail(const char* file, int line, const std::string& msg) {
    ++failures();
    std::printf("  FAIL %s:%d: %s\n", file, line, msg.c_str());
}

inline uint32_t fbits(float f) { uint32_t u; std::memcpy(&u, &f, 4); return u; }
inline float ffrom(uint32_t u) { float f; std::memcpy(&f, &u, 4); return f; }

inline std::string hex32(uint32_t v) {
    char b[16];
    std::snprintf(b, sizeof b, "0x%08x", v);
    return b;
}

// 逐字节比较，返回首个差异下标；相同返回 -1
inline long first_diff(const void* a, const void* b, size_t n) {
    const unsigned char* pa = static_cast<const unsigned char*>(a);
    const unsigned char* pb = static_cast<const unsigned char*>(b);
    for (size_t i = 0; i < n; ++i)
        if (pa[i] != pb[i]) return static_cast<long>(i);
    return -1;
}

inline bool bytes_equal(const std::vector<uint8_t>& a, const std::vector<uint8_t>& b, long* where) {
    if (a.size() != b.size()) { *where = -2; return false; }
    *where = first_diff(a.data(), b.data(), a.size());
    return *where < 0;
}

// 把一次完整运行的全部输出收集成字节流，跑两遍并逐位比较
inline bool run_twice_identical(const std::function<std::vector<uint8_t>()>& run, long* where) {
    std::vector<uint8_t> a = run();
    std::vector<uint8_t> b = run();
    return bytes_equal(a, b, where);
}

template <class T>
inline void append_bytes(std::vector<uint8_t>& out, const T* p, size_t count) {
    const uint8_t* b = reinterpret_cast<const uint8_t*>(p);
    out.insert(out.end(), b, b + sizeof(T) * count);
}

inline int run_all(int argc, char** argv) {
    const char* filter = argc > 1 ? argv[1] : nullptr;
    int ran = 0;
    for (auto& t : registry()) {
        if (filter && std::strstr(t.name, filter) == nullptr) continue;
        int before = failures();
        t.fn();
        ++ran;
        std::printf("[%s] %s\n", failures() == before ? " ok " : "FAIL", t.name);
    }
    std::printf("%d tests, %d checks, %d failures\n", ran, checks(), failures());
    return failures() == 0 ? 0 : 1;
}

}  // namespace tfw

#define TFW_CAT2(a, b) a##b
#define TFW_CAT(a, b) TFW_CAT2(a, b)
#define TEST(name)                                                   \
    static void name();                                              \
    static tfw::Registrar TFW_CAT(reg_, name)(#name, &name);         \
    static void name()

#define CHECK(cond)                                                                  \
    do {                                                                             \
        ++tfw::checks();                                                             \
        if (!(cond)) tfw::report_fail(__FILE__, __LINE__, "CHECK(" #cond ")");       \
    } while (0)

#define CHECK_EQ(a, b)                                                               \
    do {                                                                             \
        ++tfw::checks();                                                             \
        auto va_ = (a);                                                              \
        auto vb_ = (b);                                                              \
        if (!(va_ == vb_))                                                           \
            tfw::report_fail(__FILE__, __LINE__,                                     \
                             std::string(#a " == " #b " (") + std::to_string(va_) +  \
                                 " vs " + std::to_string(vb_) + ")");                \
    } while (0)

// 单精度逐位相等
#define CHECK_BITS(a, b)                                                             \
    do {                                                                             \
        ++tfw::checks();                                                             \
        uint32_t ua_ = tfw::fbits(a), ub_ = tfw::fbits(b);                           \
        if (ua_ != ub_)                                                              \
            tfw::report_fail(__FILE__, __LINE__,                                     \
                             std::string(#a " bits " + tfw::hex32(ua_) + " != " #b   \
                                         " bits " + tfw::hex32(ub_)));               \
    } while (0)

#define TFW_MAIN() \
    int main(int argc, char** argv) { return tfw::run_all(argc, argv); }
