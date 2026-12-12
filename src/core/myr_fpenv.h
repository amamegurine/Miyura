// SPDX-FileCopyrightText: 2026 amamegurine
// SPDX-License-Identifier: MPL-2.0
// 硬件浮点环境检查。地基文件。
#pragma once

namespace miyura {
// 当前线程：FTZ/DAZ 关闭且舍入模式为就近取偶时返回 true
bool fp_env_ok();
}  // namespace miyura
