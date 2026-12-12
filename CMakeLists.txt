# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
# Miyura 参考核心构建
# 严格浮点：精确浮点语义、禁止快速数学、禁止融合乘加收缩。
# 受支持编译器：MSVC（cl）与 Clang（clang-cl / clang）。目标平台：x86-64。
cmake_minimum_required(VERSION 3.20)
project(miyura VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
  message(FATAL_ERROR "Miyura v1 参考模式只支持 64 位目标（S5-19、S7 附录 A）")
endif()

# ---------------------------------------------------------------- 严格浮点选项
if(MSVC)
  # cl 与 clang-cl 都走这里。/fp:precise：不重排、不用倒数代替除法；VS2022 起不加 /fp:contract
  # 就不生成收缩。x64 默认 /arch:SSE2，不会用 x87 扩展精度，也没有 FMA 指令可用。
  set(MIYURA_FP_FLAGS /fp:precise)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    list(APPEND MIYURA_FP_FLAGS /clang:-ffp-contract=off /clang:-fno-fast-math)
  endif()
  set(MIYURA_WARN_FLAGS /W4 /permissive- /wd4324)
  add_compile_options(/utf-8)  # 源文件均为无 BOM 的 UTF-8
else()
  set(MIYURA_FP_FLAGS -ffp-contract=off -fno-fast-math -fno-unsafe-math-optimizations
                      -fno-finite-math-only -mno-fma)
  set(MIYURA_WARN_FLAGS -Wall -Wextra)
endif()

# src/core/ 下新增的 .cpp 自动纳入（子任务新增文件不需要改构建）
file(GLOB MIYURA_CORE_CPP CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/core/*.cpp)
set(MIYURA_CORE_SOURCES src/math/myr_sfmath.cpp ${MIYURA_CORE_CPP})

# 静态库：测试直接链接（含内部符号）
add_library(miyura_static STATIC ${MIYURA_CORE_SOURCES})
target_include_directories(miyura_static PUBLIC include PRIVATE src)
target_compile_options(miyura_static PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})

# 测试构建专属静态库：定义 MIYURA_ENABLE_TEST_FIXTURES，注册表额外含私有段测试夹具、
# 每帧校验定位只写接收端与计数预置钩子。只供核心测试链接；公开产物（miyura、miyura_rig）绝不含夹具。
add_library(miyura_test_static STATIC ${MIYURA_CORE_SOURCES})
target_include_directories(miyura_test_static PUBLIC include PRIVATE src)
target_compile_options(miyura_test_static PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
target_compile_definitions(miyura_test_static PUBLIC MIYURA_ENABLE_TEST_FIXTURES=1)
# 纯核心动态库：对外输出 miyura_kernel.dll（仅含 src/core 与 src/math，供自研引擎直接调用底层求解器）
add_library(miyura SHARED ${MIYURA_CORE_SOURCES})
set_target_properties(miyura PROPERTIES OUTPUT_NAME "miyura_kernel")
target_include_directories(miyura PUBLIC include PRIVATE src)
target_compile_definitions(miyura PRIVATE MIYURA_BUILD_SHARED)
# 运行库保持动态链接（/MD）：静态链接会把 CRT 自带的 FMA 代码路径带进产物，破坏下面的检查
target_compile_options(miyura PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
target_compile_definitions(miyura PRIVATE MIYURA_BUILD_ID="miyura-${PROJECT_VERSION}-${CMAKE_CXX_COMPILER_ID}")
target_compile_definitions(miyura_static PRIVATE MIYURA_BUILD_ID="miyura-${PROJECT_VERSION}-${CMAKE_CXX_COMPILER_ID}")
target_compile_definitions(miyura_test_static PRIVATE MIYURA_BUILD_ID="miyura-${PROJECT_VERSION}-${CMAKE_CXX_COMPILER_ID}")

# 不改变核心的任何行为。起链接 miyura_static：模型构建用核心 miyura_create 验证，几何用核心的正确舍入三角函数（src/math/sfmath）。
# 对外动态库输出命名为 miyura.dll / miyura.lib，供 Blender / UE5 等宿主直接分发加载。
file(GLOB MIYURA_RIG_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/rig/src/*.cpp)
set(MIYURA_RIG_BUILD_ID_DEF MIYURA_RIG_BUILD_ID="miyura_rig-${PROJECT_VERSION}-${CMAKE_CXX_COMPILER_ID}")

add_library(miyura_rig_static STATIC ${MIYURA_RIG_SOURCES})
target_include_directories(miyura_rig_static PUBLIC rig/include PRIVATE rig/src src)
target_link_libraries(miyura_rig_static PUBLIC miyura_static)
target_compile_options(miyura_rig_static PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
target_compile_definitions(miyura_rig_static PRIVATE ${MIYURA_RIG_BUILD_ID_DEF})

add_library(miyura_rig SHARED ${MIYURA_RIG_SOURCES})
set_target_properties(miyura_rig PROPERTIES OUTPUT_NAME "miyura")
target_include_directories(miyura_rig PUBLIC rig/include PRIVATE rig/src src)
target_link_libraries(miyura_rig PRIVATE miyura_static)
target_compile_definitions(miyura_rig PRIVATE MIYURA_RIG_BUILD_SHARED ${MIYURA_RIG_BUILD_ID_DEF})
target_compile_options(miyura_rig PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})

# ---------------------------------------------------------------- 测试
enable_testing()

function(miyura_test name)
  add_executable(${name} ${ARGN})
  target_include_directories(${name} PRIVATE src tests tests/util)
  if(name MATCHES "^test_rig_")  # rig 测试：链接 miyura_rig_static（其下为公开构建的 miyura_static），可见内部头文件与预设目录
    target_link_libraries(${name} PRIVATE miyura_static miyura_rig_static)
    target_include_directories(${name} PRIVATE rig/src)
    target_compile_definitions(${name} PRIVATE MIYURA_RIG_PRESET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/rig/presets")
  else()  # 核心测试：链接测试构建（含夹具）
    target_link_libraries(${name} PRIVATE miyura_test_static)
  endif()
  target_compile_options(${name} PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
  target_compile_definitions(${name} PRIVATE MIYURA_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")
  add_test(NAME ${name} COMMAND ${name})
endfunction()

# tests/test_*.cpp 各自成为一个测试程序，共用 tests/util/*.cpp
file(GLOB MIYURA_TEST_UTIL CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/util/*.cpp)
file(GLOB MIYURA_TEST_MAINS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/myr_test_*.cpp ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_*.cpp)
foreach(src ${MIYURA_TEST_MAINS})
  get_filename_component(tname ${src} NAME_WE)
  miyura_test(${tname} ${src} ${MIYURA_TEST_UTIL})
endforeach()

# 公开头文件按纯 C11 编译，其中的静态断言在 C 编译器下同样生效
add_executable(myr_test_abi_c tests/myr_test_abi_c.c)
target_link_libraries(myr_test_abi_c PRIVATE miyura_static)
target_compile_options(myr_test_abi_c PRIVATE ${MIYURA_FP_FLAGS})
if(MSVC)
  target_compile_options(myr_test_abi_c PRIVATE /std:c11)
endif()
add_test(NAME myr_test_abi_c COMMAND myr_test_abi_c)

# rig 公开头文件同样按纯 C11 编译
add_executable(test_rig_abi_c tests/test_rig_abi_c.c)
target_link_libraries(test_rig_abi_c PRIVATE miyura_rig_static)
target_compile_options(test_rig_abi_c PRIVATE ${MIYURA_FP_FLAGS})
if(MSVC)
  target_compile_options(test_rig_abi_c PRIVATE /std:c11)
endif()
add_test(NAME test_rig_abi_c COMMAND test_rig_abi_c)

# 会话层性能基准（始终返回 0，按 perf 标签归类）
add_executable(bench_rig_session rig/bench/bench_rig_session.cpp)
target_link_libraries(bench_rig_session PRIVATE miyura_rig_static miyura_static)
target_compile_definitions(bench_rig_session PRIVATE MIYURA_RIG_PRESET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/rig/presets")
target_compile_options(bench_rig_session PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
add_test(NAME bench_rig_session COMMAND bench_rig_session)
set_tests_properties(bench_rig_session PROPERTIES LABELS "perf")

# 构建产物中不得出现融合乘加指令
if(MSVC)
  get_filename_component(MIYURA_LINKER_DIR "${CMAKE_LINKER}" DIRECTORY)
  find_program(MIYURA_DUMPBIN dumpbin HINTS "${MIYURA_LINKER_DIR}")
  if(MIYURA_DUMPBIN)
    add_test(NAME no_fma_instructions
             COMMAND ${CMAKE_COMMAND} -DDUMPBIN=${MIYURA_DUMPBIN} -DBIN=$<TARGET_FILE:miyura>
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_no_fma.cmake)
    add_test(NAME no_fma_instructions_rig
             COMMAND ${CMAKE_COMMAND} -DDUMPBIN=${MIYURA_DUMPBIN} -DBIN=$<TARGET_FILE:miyura_rig>
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_no_fma.cmake)
  endif()
endif()

# Blender 宿主薄层测试
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_host.py)
    add_test(NAME test_blender_host
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_host.py
                     $<TARGET_FILE:miyura_rig>)
  endif()
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_pmx.py)
    add_test(NAME test_blender_pmx
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_pmx.py
                     $<TARGET_FILE:miyura_rig>)
  endif()
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_vrm.py)
    add_test(NAME test_blender_vrm
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_vrm.py
                     $<TARGET_FILE:miyura_rig>)
  endif()
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_meshfit.py)
    add_test(NAME test_blender_meshfit
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_meshfit.py
                     $<TARGET_FILE:miyura_rig>)
  endif()
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_011.py)
    add_test(NAME test_blender_011
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_011.py
                     $<TARGET_FILE:miyura_rig>)
  endif()
endif()

# 一次性验证工具（不进 ctest）：穷举 / 大样本核对数学函数快速路径
add_executable(verify_math tools/verify_math.cpp)
target_link_libraries(verify_math PRIVATE miyura_static)
target_include_directories(verify_math PRIVATE src)
target_compile_options(verify_math PRIVATE ${MIYURA_FP_FLAGS})

# Blender 扩展安装包测试：打包到临时目录并检查 zip 结构与包内 DLL / 预设查找
if(Python3_Interpreter_FOUND)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_package.py)
    add_test(NAME test_blender_package
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_blender_package.py
                     $<TARGET_FILE:miyura_rig>)
  endif()
  # 真实 Blender 烘焙冒烟：仅当配置时环境变量 MIYURA_BLENDER_EXE 指向 blender.exe 才注册
  if(DEFINED ENV{MIYURA_BLENDER_EXE} AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tools/package_blender.py)
    add_test(NAME blender_smoke_real
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/package_blender.py
                     --dll $<TARGET_FILE:miyura_rig> --out ${CMAKE_BINARY_DIR}/dist_smoke)
    set_tests_properties(blender_smoke_real PROPERTIES FIXTURES_SETUP miyura_blender_zip)
    add_test(NAME blender_smoke_real_run
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/blender_smoke.py
                     $ENV{MIYURA_BLENDER_EXE}
                     ${CMAKE_BINARY_DIR}/dist_smoke)
    set_tests_properties(blender_smoke_real_run PROPERTIES FIXTURES_REQUIRED miyura_blender_zip)
  endif()
endif()

# S3-UE5：UE5 宿主胶水测试（不依赖 UE 安装）。文件名不匹配 test_rig_*，上面的通配收集会让它链接核心测试构建，
# 这里改成链接 rig 静态库并补上 rig 内部头文件、胶水头文件与预设目录。
if(TARGET test_ue5_glue)
  set_target_properties(test_ue5_glue PROPERTIES LINK_LIBRARIES "miyura_static;miyura_rig_static")
  target_include_directories(test_ue5_glue PRIVATE rig/src ${CMAKE_CURRENT_SOURCE_DIR}/hosts/ue5/MiyuraUE/Source/MiyuraRuntime/Public)
  target_compile_definitions(test_ue5_glue PRIVATE MIYURA_RIG_PRESET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/rig/presets")
endif()
# S3-UE5：插件目录结构与约束检查（纯 Python，不依赖 UE）
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND)
  if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ue5_layout.py)
    add_test(NAME test_ue5_layout
             COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ue5_layout.py ${CMAKE_CURRENT_SOURCE_DIR})
  endif()
endif()
if(Python3_Interpreter_FOUND AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/docs/CAPABILITIES.md)
  add_test(NAME test_capabilities_doc
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_capabilities.py
                   --check --root ${CMAKE_CURRENT_SOURCE_DIR})
endif()
