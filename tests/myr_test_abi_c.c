// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
/* 公开头文件按纯 C11 编译；静态断言在 C 下同样生效。并做一次 C 侧调用。 */
#include <stdio.h>
#include <string.h>

#include "miyura/miyura.h"

int main(void) {
    MiyuraVersionInfo info;
    memset(&info, 0, sizeof info);
    info.struct_size = (uint32_t)sizeof info;
    if (miyura_query_version(&info) != MIYURA_OK) return 1;
    if (info.abi_major != 1 || info.abi_minor != 3) return 2; /* v1.3 */
    if (info.supported_profile_count != 2 || info.supported_profiles == NULL || info.supported_profiles[0] != 1 ||
        info.supported_profiles[1] != 2)
        return 3; /* 档案 {1, 2} */
    /* 清单按已实现扩展集合推导：计数为 0 时指针为空，否则非空且编号升序、版本 1 */
    if ((info.supported_extension_count == 0) != (info.supported_extensions == NULL)) return 4;
    {
        unsigned i;
        for (i = 0; i < info.supported_extension_count; ++i) {
            if (info.supported_extensions[i].version < 1) return 4;
            if (i > 0 && !(info.supported_extensions[i - 1].extension_id < info.supported_extensions[i].extension_id ||
                           (info.supported_extensions[i - 1].extension_id == info.supported_extensions[i].extension_id &&
                            info.supported_extensions[i - 1].version < info.supported_extensions[i].version)))
                return 4; /* 按编号 / 版本升序（X4 版本 1/2/3） */
        }
    }
    if (info.build_id == NULL || info.build_id[0] == '\0') return 5;
    if (miyura_query_version(NULL) != MIYURA_ERR_NULL_POINTER) return 6;
    if (miyura_destroy(NULL) != MIYURA_OK) return 7;
    printf("C11 ABI ok: %s\n", info.build_id);
    return 0;
}
