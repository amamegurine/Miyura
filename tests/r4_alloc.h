// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 全局 operator new/delete 替换与按线程计数（仿 test_r3_alloc.cpp）。每个可执行文件只能包含一次。
#pragma once
#include <cstddef>
#include <cstdlib>
#include <new>

// ------------------------------------------------------------------ 全局堆分配计数器（线程局部）
namespace {
thread_local bool g_track = false;
thread_local size_t g_count = 0;

void* raw_alloc(size_t sz, size_t align) {
    if (g_track) ++g_count;
    size_t n = sz == 0 ? 1 : sz;
#if defined(_WIN32)
    return _aligned_malloc(n, align < 16 ? 16 : align);
#else
    if (align <= alignof(std::max_align_t)) return std::malloc(n);
    size_t rem = n % align;
    if (rem != 0) n += align - rem;
    return std::aligned_alloc(align, n);
#endif
}
void raw_free(void* p) noexcept {
    if (!p) return;
#if defined(_WIN32)
    _aligned_free(p);
#else
    std::free(p);
#endif
}

struct AllocScope {
    AllocScope() {
        g_count = 0;
        g_track = true;
    }
    ~AllocScope() { g_track = false; }
    size_t count() const { return g_count; }
};
}  // namespace

void* operator new(std::size_t sz) {
    if (void* p = raw_alloc(sz, 16)) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t sz) {
    if (void* p = raw_alloc(sz, 16)) return p;
    throw std::bad_alloc();
}
void* operator new(std::size_t sz, const std::nothrow_t&) noexcept { return raw_alloc(sz, 16); }
void* operator new[](std::size_t sz, const std::nothrow_t&) noexcept { return raw_alloc(sz, 16); }
void* operator new(std::size_t sz, std::align_val_t al) {
    if (void* p = raw_alloc(sz, static_cast<size_t>(al))) return p;
    throw std::bad_alloc();
}
void* operator new[](std::size_t sz, std::align_val_t al) {
    if (void* p = raw_alloc(sz, static_cast<size_t>(al))) return p;
    throw std::bad_alloc();
}
void* operator new(std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept {
    return raw_alloc(sz, static_cast<size_t>(al));
}
void* operator new[](std::size_t sz, std::align_val_t al, const std::nothrow_t&) noexcept {
    return raw_alloc(sz, static_cast<size_t>(al));
}
void operator delete(void* p) noexcept { raw_free(p); }
void operator delete[](void* p) noexcept { raw_free(p); }
void operator delete(void* p, std::size_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::size_t) noexcept { raw_free(p); }
void operator delete(void* p, const std::nothrow_t&) noexcept { raw_free(p); }
void operator delete[](void* p, const std::nothrow_t&) noexcept { raw_free(p); }
void operator delete(void* p, std::align_val_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::align_val_t) noexcept { raw_free(p); }
void operator delete(void* p, std::size_t, std::align_val_t) noexcept { raw_free(p); }
void operator delete[](void* p, std::size_t, std::align_val_t) noexcept { raw_free(p); }
void operator delete(void* p, std::align_val_t, const std::nothrow_t&) noexcept { raw_free(p); }
void operator delete[](void* p, std::align_val_t, const std::nothrow_t&) noexcept { raw_free(p); }

