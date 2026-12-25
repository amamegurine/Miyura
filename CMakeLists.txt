# SPDX-FileCopyrightText: 2026 amamegurine
# SPDX-License-Identifier: MPL-2.0
cmake_minimum_required(VERSION 3.20)
project(miyura VERSION 0.1.2 LANGUAGES C CXX)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
  message(FATAL_ERROR "Miyura v0.1.2 only supports 64-bit targets")
endif()

option(MIYURA_BUILD_RIG "Build the Miyura Rig assembly layer and its tests" ON)
option(MIYURA_RIG_EXPERIMENTS "Export the ablation switches of the rig builder (never for a release build)" OFF)

# ---- Strict binary32 floating-point options (Windows x64 MSVC & clang-cl) ----
if(MSVC)
  set(MIYURA_FP_FLAGS /fp:precise)
  if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    list(APPEND MIYURA_FP_FLAGS /clang:-ffp-contract=off /clang:-fno-fast-math)
  endif()
  set(MIYURA_WARN_FLAGS /W4 /permissive- /wd4324)
  add_compile_options(/utf-8)
else()
  set(MIYURA_FP_FLAGS -ffp-contract=off -fno-fast-math -fno-unsafe-math-optimizations
                      -fno-finite-math-only -mno-fma)
  set(MIYURA_WARN_FLAGS -Wall -Wextra)
endif()

# ---- Core libraries ----
# Layered one way: math -> common -> topo & state -> collision -> cloth -> chain -> runtime
set(MIYURA_CORE_SOURCES)
foreach(layer math common topo state collision cloth chain runtime)
  file(GLOB MIYURA_LAYER_CPP CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/${layer}/*.cpp)
  list(APPEND MIYURA_CORE_SOURCES ${MIYURA_LAYER_CPP})
endforeach()
list(SORT MIYURA_CORE_SOURCES)

# ---- Frozen 0.1.1 backend (behaviour profiles 1 and 2; always compiled in) ----
# src/frozen_v1 is the 0.1.1 solver. myr_frozen_rename.h (forced include, generated)
# renames every symbol with linkage. Own include paths only, never the native src/.
# Built as two object libraries: miyura_frozen_v1 (public build, no test fixtures) for miyura_static and the shared
# library, miyura_frozen_v1_test (MIYURA_ENABLE_TEST_FIXTURES=1) for miyura_test_static.
file(GLOB MIYURA_FROZEN_SOURCES CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/src/frozen_v1/core/*.cpp
                                                  ${CMAKE_CURRENT_SOURCE_DIR}/src/frozen_v1/math/*.cpp)
list(SORT MIYURA_FROZEN_SOURCES)
function(miyura_frozen_objects name)
  add_library(${name} OBJECT ${MIYURA_FROZEN_SOURCES})
  target_include_directories(${name} PRIVATE src/frozen_v1/include src/frozen_v1)
  target_compile_definitions(${name} PRIVATE MIYURA_BUILD_ID="miyura-0.1.0-${CMAKE_CXX_COMPILER_ID}" ${ARGN})
  if(MSVC)
    target_compile_options(${name} PRIVATE ${MIYURA_FP_FLAGS} /w
                           /FI${CMAKE_CURRENT_SOURCE_DIR}/src/frozen_v1/myr_frozen_rename.h)
  else()
    target_compile_options(${name} PRIVATE ${MIYURA_FP_FLAGS} -w
                           -include ${CMAKE_CURRENT_SOURCE_DIR}/src/frozen_v1/myr_frozen_rename.h)
  endif()
endfunction()
miyura_frozen_objects(miyura_frozen_v1)
miyura_frozen_objects(miyura_frozen_v1_test MIYURA_ENABLE_TEST_FIXTURES=1)
set(MIYURA_FROZEN_OBJECTS $<TARGET_OBJECTS:miyura_frozen_v1>)

add_library(miyura_static STATIC ${MIYURA_CORE_SOURCES} ${MIYURA_FROZEN_OBJECTS})
target_include_directories(miyura_static PUBLIC include PRIVATE src)
target_compile_options(miyura_static PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
target_compile_definitions(miyura_static PRIVATE MIYURA_BUILD_ID="miyura-${PROJECT_VERSION}-${CMAKE_CXX_COMPILER_ID}")

add_library(miyura_test_static STATIC ${MIYURA_CORE_SOURCES} $<TARGET_OBJECTS:miyura_frozen_v1_test>)
target_include_directories(miyura_test_static PUBLIC include PRIVATE src)
target_compile_options(miyura_test_static PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
target_compile_definitions(miyura_test_static PUBLIC MIYURA_ENABLE_TEST_FIXTURES=1)
target_compile_definitions(miyura_test_static PRIVATE MIYURA_BUILD_ID="miyura-${PROJECT_VERSION}-${CMAKE_CXX_COMPILER_ID}")

add_library(miyura SHARED ${MIYURA_CORE_SOURCES} ${MIYURA_FROZEN_OBJECTS})
set_target_properties(miyura PROPERTIES OUTPUT_NAME "miyura_kernel")
target_include_directories(miyura PUBLIC include PRIVATE src)
target_compile_definitions(miyura PRIVATE MIYURA_BUILD_SHARED MIYURA_BUILD_ID="miyura-${PROJECT_VERSION}-${CMAKE_CXX_COMPILER_ID}")
target_compile_options(miyura PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})

# ---- Rig libraries ----
if(MIYURA_BUILD_RIG)
  # Layered one way: common -> text -> schema -> topo -> fit -> build -> session -> api
  set(MIYURA_RIG_SOURCES)
  foreach(layer common text schema topo fit build session api)
    file(GLOB MIYURA_LAYER_CPP CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/rig/src/${layer}/*.cpp)
    list(APPEND MIYURA_RIG_SOURCES ${MIYURA_LAYER_CPP})
  endforeach()
  list(SORT MIYURA_RIG_SOURCES)
  # Built-in presets and naming rules shipped with the library, compiled in as bytes (compact assets name them
  # by digest and rebuild from them without the host loading any document).
  set(MIYURA_RIG_GEN ${CMAKE_CURRENT_BINARY_DIR}/rig_gen)
  set(MIYURA_RIG_BUILTIN_INC ${MIYURA_RIG_GEN}/miyura_rig_builtin_docs.inc)
  set(_builtin_text "")
  foreach(doc default_presets naming_rules)
    set(_src ${CMAKE_CURRENT_SOURCE_DIR}/rig/presets/${doc}.json)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${_src})
    file(READ ${_src} _hex HEX)
    string(LENGTH "${_hex}" _n)
    math(EXPR _n "${_n} / 2")
    string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," _hex "${_hex}")
    string(APPEND _builtin_text "static const unsigned char kBuiltin_${doc}[${_n}] = {${_hex}};\n")
  endforeach()
  file(WRITE ${MIYURA_RIG_BUILTIN_INC}.tmp "${_builtin_text}")
  configure_file(${MIYURA_RIG_BUILTIN_INC}.tmp ${MIYURA_RIG_BUILTIN_INC} COPYONLY)
  set(MIYURA_RIG_BUILD_ID_DEF MIYURA_RIG_BUILD_ID="miyura_rig-${PROJECT_VERSION}-${CMAKE_CXX_COMPILER_ID}")

  add_library(miyura_rig_static STATIC ${MIYURA_RIG_SOURCES})
  target_include_directories(miyura_rig_static PUBLIC rig/include PRIVATE rig/src src ${MIYURA_RIG_GEN})
  target_link_libraries(miyura_rig_static PUBLIC miyura_static)
  target_compile_options(miyura_rig_static PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
  target_compile_definitions(miyura_rig_static PRIVATE ${MIYURA_RIG_BUILD_ID_DEF})

  add_library(miyura_rig SHARED ${MIYURA_RIG_SOURCES})
  set_target_properties(miyura_rig PROPERTIES OUTPUT_NAME "miyura")
  target_include_directories(miyura_rig PUBLIC rig/include PRIVATE rig/src src ${MIYURA_RIG_GEN})
  target_link_libraries(miyura_rig PRIVATE miyura_static)
  target_compile_definitions(miyura_rig PRIVATE MIYURA_RIG_BUILD_SHARED ${MIYURA_RIG_BUILD_ID_DEF})
  target_compile_options(miyura_rig PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
  if(MIYURA_RIG_EXPERIMENTS)
    target_compile_definitions(miyura_rig PRIVATE MIYURA_RIG_EXPERIMENTS=1)
  endif()
endif()

# ---- Tests ----
enable_testing()

function(miyura_test name)
  add_executable(${name} ${ARGN})
  target_include_directories(${name} PRIVATE src tests tests/util)
  if(name MATCHES "^test_rig_")
    target_link_libraries(${name} PRIVATE miyura_static miyura_rig_static)
    target_include_directories(${name} PRIVATE rig/src)
    target_compile_definitions(${name} PRIVATE MIYURA_RIG_PRESET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/rig/presets")
  else()
    target_link_libraries(${name} PRIVATE miyura_test_static)
  endif()
  target_compile_options(${name} PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
  target_compile_definitions(${name} PRIVATE MIYURA_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data")
  add_test(NAME ${name} COMMAND ${name})
endfunction()

file(GLOB MIYURA_TEST_UTIL CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/util/*.cpp)
file(GLOB MIYURA_CORE_TEST_MAINS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/myr_test_*.cpp)
foreach(src ${MIYURA_CORE_TEST_MAINS})
  get_filename_component(tname ${src} NAME_WE)
  miyura_test(${tname} ${src} ${MIYURA_TEST_UTIL})
endforeach()
target_link_libraries(myr_test_r1_profiles PRIVATE miyura_v1_fixture)
target_link_libraries(myr_test_r1_digests PRIVATE miyura_v1_fixture)
target_link_libraries(myr_test_r1_compare PRIVATE miyura_v1_fixture)
target_link_libraries(myr_test_r1_snapshot PRIVATE miyura_v1_fixture)
# v2 snapshots between an earlier core DLL and this build's core DLL (loaded side by side).
# MIYURA_BASELINE_DLL: an earlier miyura_kernel.dll; copied under another name so both can be loaded at once.
set(MIYURA_BASELINE_DLL "" CACHE FILEPATH "earlier core DLL for the v2 snapshot exchange test")
if(WIN32 AND MIYURA_BASELINE_DLL AND EXISTS "${MIYURA_BASELINE_DLL}")
  configure_file("${MIYURA_BASELINE_DLL}" "${CMAKE_CURRENT_BINARY_DIR}/miyura_kernel_baseline.dll" COPYONLY)
  miyura_test(myr_test_r1_snapx tests/r1_snapx/myr_test_r1_snapx.cpp ${MIYURA_TEST_UTIL})
  add_dependencies(myr_test_r1_snapx miyura)
  target_compile_definitions(myr_test_r1_snapx PRIVATE
    MYR_DLL_BASE="${CMAKE_CURRENT_BINARY_DIR}/miyura_kernel_baseline.dll"
    MYR_DLL_NEW="$<TARGET_FILE:miyura>")
endif()

# Frozen backend acceptance: the 0.1.1 test sources under tests/frozen_v1,
# compiled unchanged against the v1 family through the shim headers in tests/frozen_v1/compat. The _ex variant creates
# every instance through miyura_create_ex (profile 1/2 + legacy_config) instead of miyura_v1_create.
add_library(miyura_v1_compat_ex STATIC tests/frozen_v1/compat_create_ex.cpp)
target_link_libraries(miyura_v1_compat_ex PUBLIC miyura_test_static)
target_compile_options(miyura_v1_compat_ex PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
function(miyura_v1_test name)
  add_executable(${name} ${ARGN} tests/frozen_v1/util/test_util.cpp)
  target_include_directories(${name} BEFORE PRIVATE tests/frozen_v1/compat tests/frozen_v1 tests/frozen_v1/util src)
  target_link_libraries(${name} PRIVATE miyura_v1_compat_ex)
  target_compile_options(${name} PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
  target_compile_definitions(${name} PRIVATE MIYURA_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/tests/data" _CRT_SECURE_NO_WARNINGS)
  if(MSVC)
    target_compile_options(${name} PRIVATE /wd4189)  # the copies are kept byte-identical; do not fix them here
  endif()
  if(CMAKE_CXX_COMPILER_ID STREQUAL "Clang")
    target_compile_options(${name} PRIVATE -Wno-unused-function -Wno-unused-variable)
  endif()
  add_test(NAME ${name} COMMAND ${name})
endfunction()
foreach(t c3_probe core m0 m1_validation m2 m3_integration m4 m5 m6_batch m7_digest m8_abi q0449_c1c2 r3_diag m8_golden)
  miyura_v1_test(myr_test_v1_${t} tests/frozen_v1/myr_test_${t}.cpp)
endforeach()
miyura_v1_test(myr_test_v1_m8_golden_ex tests/frozen_v1/myr_test_m8_golden.cpp)
# Frozen-backend fixtures for the 2.x-side tests (only miyura_v1.h exposed)
add_library(miyura_v1_fixture STATIC tests/frozen_v1/v1_fixture.cpp tests/frozen_v1/util/test_util.cpp)
target_include_directories(miyura_v1_fixture BEFORE PRIVATE tests/frozen_v1/compat tests/frozen_v1/util src
                           PUBLIC tests/frozen_v1)
target_link_libraries(miyura_v1_fixture PUBLIC miyura_test_static)
target_compile_options(miyura_v1_fixture PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
# The frozen copies and the generated glue are current
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_Interpreter_FOUND AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_frozen_rename.py)
  add_test(NAME frozen_v1_sources_check
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_frozen_rename.py --check)
  add_test(NAME questions_archive_sealed
           COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_questions_archive.py)
endif()
# Profile 1/2 reference outputs recorded from the 0.1.1 build (tests/data/frozen_v1_ref)
miyura_v1_test(myr_test_v1_frozen_ref tests/frozen_ref/myr_test_v1_frozen_ref.cpp)
miyura_v1_test(myr_test_v1_frozen_ref_ex tests/frozen_ref/myr_test_v1_frozen_ref.cpp)
target_compile_definitions(myr_test_v1_frozen_ref_ex PRIVATE MYR_V1_COMPAT_VIA_CREATE_EX)
target_compile_definitions(myr_test_v1_m8_golden_ex PRIVATE MYR_V1_COMPAT_VIA_CREATE_EX)

# Pure C11 Core ABI test
add_executable(myr_test_abi_c tests/myr_test_abi_c.c)
target_link_libraries(myr_test_abi_c PRIVATE miyura_static)
target_compile_options(myr_test_abi_c PRIVATE ${MIYURA_FP_FLAGS})
if(MSVC)
  target_compile_options(myr_test_abi_c PRIVATE /std:c11)
endif()
add_test(NAME myr_test_abi_c COMMAND myr_test_abi_c)

# Exhaustive / high-sample math verification tool (invoked directly by gate)
add_executable(verify_math tools/verify_math.cpp)
target_link_libraries(verify_math PRIVATE miyura_static)
target_include_directories(verify_math PRIVATE src)
target_compile_options(verify_math PRIVATE ${MIYURA_FP_FLAGS})

# Zero FMA instruction gate
if(MSVC)
  get_filename_component(MIYURA_LINKER_DIR "${CMAKE_LINKER}" DIRECTORY)
  find_program(MIYURA_DUMPBIN dumpbin HINTS "${MIYURA_LINKER_DIR}")
  if(MIYURA_DUMPBIN)
    add_test(NAME no_fma_instructions
             COMMAND ${CMAKE_COMMAND} -DDUMPBIN=${MIYURA_DUMPBIN} -DBIN=$<TARGET_FILE:miyura>
                     -P ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_no_fma.cmake)
    if(MIYURA_BUILD_RIG)
      add_test(NAME no_fma_instructions_rig
               COMMAND ${CMAKE_COMMAND} -DDUMPBIN=${MIYURA_DUMPBIN} -DBIN=$<TARGET_FILE:miyura_rig>
                       -P ${CMAKE_CURRENT_SOURCE_DIR}/tools/check_no_fma.cmake)
    endif()
  endif()
endif()

# Rig tests and benchmark (enabled when MIYURA_BUILD_RIG=ON).
if(MIYURA_BUILD_RIG)
  file(GLOB MIYURA_RIG_TEST_MAINS CONFIGURE_DEPENDS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_rig_*.cpp)
  foreach(src ${MIYURA_RIG_TEST_MAINS})
    get_filename_component(tname ${src} NAME_WE)
    miyura_test(${tname} ${src} ${MIYURA_TEST_UTIL})
  endforeach()

  add_executable(test_rig_abi_c tests/test_rig_abi_c.c)
  target_link_libraries(test_rig_abi_c PRIVATE miyura_rig_static)
  target_compile_definitions(test_rig_abi_c PRIVATE MIYURA_RIG_PRESET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/rig/presets")
  target_compile_options(test_rig_abi_c PRIVATE ${MIYURA_FP_FLAGS})
  if(MSVC)
    target_compile_options(test_rig_abi_c PRIVATE /std:c11)
  endif()
  add_test(NAME test_rig_abi_c COMMAND test_rig_abi_c)

  add_executable(bench_rig_session rig/bench/bench_rig_session.cpp)
  target_link_libraries(bench_rig_session PRIVATE miyura_rig_static miyura_static)
  target_include_directories(bench_rig_session PRIVATE tests)
  target_compile_definitions(bench_rig_session PRIVATE MIYURA_RIG_PRESET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/rig/presets")
  target_compile_options(bench_rig_session PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
  add_test(NAME bench_rig_session COMMAND bench_rig_session)
  set_tests_properties(bench_rig_session PROPERTIES LABELS "perf")

  # UE5 host glue: public rig header + the glue header only (no rig internals)
  add_executable(test_ue5_glue tests/test_ue5_glue.cpp)
  target_link_libraries(test_ue5_glue PRIVATE miyura_rig_static)
  target_include_directories(test_ue5_glue PRIVATE tests ${CMAKE_CURRENT_SOURCE_DIR}/hosts/ue5/MiyuraUE/Source/MiyuraRuntime/Public)
  target_compile_definitions(test_ue5_glue PRIVATE MIYURA_RIG_PRESET_DIR="${CMAKE_CURRENT_SOURCE_DIR}/rig/presets")
  target_compile_options(test_ue5_glue PRIVATE ${MIYURA_FP_FLAGS} ${MIYURA_WARN_FLAGS})
  add_test(NAME test_ue5_glue COMMAND test_ue5_glue)

  # Host tests: Blender add-on (mock bpy + real DLL), packaging, real-Blender smoke, UE5 plugin layout
  find_package(Python3 COMPONENTS Interpreter QUIET)
  if(Python3_Interpreter_FOUND)
    foreach(btest test_blender_host test_blender_pmx test_blender_vrm test_blender_meshfit test_blender_012 test_blender_package
                  test_rig_v2_frozen)
      if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/${btest}.py)
        add_test(NAME ${btest} COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/${btest}.py $<TARGET_FILE:miyura_rig>)
      endif()
    endforeach()
    if(DEFINED ENV{MIYURA_BLENDER_EXE} AND EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tools/package_blender.py)
      add_test(NAME blender_smoke_real
               COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/package_blender.py
                       --dll $<TARGET_FILE:miyura_rig> --out ${CMAKE_BINARY_DIR}/dist_smoke)
      set_tests_properties(blender_smoke_real PROPERTIES FIXTURES_SETUP miyura_blender_zip)
      add_test(NAME blender_smoke_real_run
               COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/blender_smoke.py
                       $ENV{MIYURA_BLENDER_EXE} ${CMAKE_BINARY_DIR}/dist_smoke)
      set_tests_properties(blender_smoke_real_run PROPERTIES FIXTURES_REQUIRED miyura_blender_zip)
    endif()
    if(EXISTS ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ue5_layout.py)
      add_test(NAME test_ue5_layout
               COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tests/test_ue5_layout.py ${CMAKE_CURRENT_SOURCE_DIR})
    endif()
  endif()
endif()
