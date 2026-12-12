# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
# 反汇编核心库，确认没有融合乘加指令。
execute_process(COMMAND "${DUMPBIN}" /disasm /nologo "${BIN}" OUTPUT_VARIABLE asm RESULT_VARIABLE rc)
if(NOT rc EQUAL 0)
  message(FATAL_ERROR "dumpbin failed: ${rc}")
endif()
string(REGEX MATCHALL "v?f(n)?m(add|sub)[0-9a-z]*" hits "${asm}")
if(hits)
  list(LENGTH hits n)
  message(FATAL_ERROR "found ${n} fused multiply-add instructions in ${BIN}")
endif()
string(LENGTH "${asm}" len)
message(STATUS "no FMA instructions in ${BIN} (${len} bytes of disassembly)")
