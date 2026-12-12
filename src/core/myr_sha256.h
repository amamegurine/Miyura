// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 核心库内置的单一 SHA-256（FIPS 180-4）。地基文件。
#pragma once

#include <cstddef>
#include <cstdint>

namespace miyura {

struct Sha256 {
    uint32_t h[8];
    uint64_t len;
    uint8_t buf[64];
    size_t used;

    Sha256();
    void update(const void* data, size_t n);
    void u8(uint8_t v) { update(&v, 1); }
    void u32(uint32_t v);  // 小端
    void i32(int32_t v) { u32(static_cast<uint32_t>(v)); }
    void f32(float v);     // 位模式小端
    void finish(uint8_t out[32]);
};

void sha256(const void* data, size_t n, uint8_t out[32]);

}  // namespace miyura
