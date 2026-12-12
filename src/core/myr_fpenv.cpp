// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// x86-64 校验 MXCSR bit 15 (FTZ)、bit 6 (DAZ)、bits 14:13 (RC)；
// AArch64 校验 FPCR bit 24 (FZ)、bits 23:22 (RMode)。
#include "myr_fpenv.h"

#include <cstdint>

#if defined(_M_X64) || defined(__x86_64__)
#  include <xmmintrin.h>
#endif

namespace miyura {

bool fp_env_ok() {
#if defined(_M_X64) || defined(__x86_64__)
    const unsigned int mask = (1u << 15) | (1u << 6) | (3u << 13);
    return (_mm_getcsr() & mask) == 0u;
#elif defined(__aarch64__)
    uint64_t fpcr = 0;
    __asm__ __volatile__("mrs %0, fpcr" : "=r"(fpcr));
    const uint64_t mask = (1ull << 24) | (3ull << 22);
    return (fpcr & mask) == 0u;
#else
#  error "unsupported architecture"
#endif
}

}  // namespace miyura
