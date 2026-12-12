@echo off
rem SPDX-FileCopyrightText: 2026 amamegurine
rem SPDX-License-Identifier: MPL-2.0
rem Usage: tools\xplat_check.cmd <msvc build dir> <clang build dir> <output dir>
rem   e.g. tools\xplat_check.cmd build\msvc\Release build\clang build\xplat
rem Builds tools\xplat_check.cpp twice (MSVC cl and clang-cl), each linked against that build's miyura_static.lib,
rem then runs: each build "run" (direct run + snapshot at the cut frame), and each build "resume" from the other's snapshot.
rem Compare the printed lines: run lines must match between builds, snapshot files must be byte-identical,
rem and every resume tail / final_state must equal the run tail / final_state.
setlocal
set MSB=%~1
set CLB=%~2
set OUT=%~3
if "%OUT%"=="" (
  echo usage: tools\xplat_check.cmd ^<msvc build dir^> ^<clang build dir^> ^<output dir^>
  exit /b 1
)
set VSDIR=
for %%E in (Enterprise Professional Community BuildTools) do (
  if exist "%ProgramFiles%\Microsoft Visual Studio\2022\%%E\VC\Auxiliary\Build\vcvars64.bat" (
    if not defined VSDIR set "VSDIR=%ProgramFiles%\Microsoft Visual Studio\2022\%%E"
  )
)
if not defined VSDIR (
  echo Visual Studio 2022 not found
  exit /b 1
)
call "%VSDIR%\VC\Auxiliary\Build\vcvars64.bat" >nul
if not exist "%OUT%" mkdir "%OUT%"
set SRC=tools\xplat_check.cpp tests\util\test_util.cpp
set FLAGS=/nologo /D_CRT_SECURE_NO_WARNINGS /EHsc /O2 /MD /std:c++17 /utf-8 /fp:precise /Iinclude /Itests\util
cl %FLAGS% %SRC% "%MSB%\miyura_static.lib" /Fo"%OUT%\\" /Fe"%OUT%\xplat_msvc.exe" || exit /b 1
"%VSDIR%\VC\Tools\Llvm\x64\bin\clang-cl.exe" %FLAGS% /clang:-ffp-contract=off /clang:-fno-fast-math %SRC% "%CLB%\miyura_static.lib" /Fo"%OUT%\\" /Fe"%OUT%\xplat_clang.exe" || exit /b 1
echo ==== run msvc
"%OUT%\xplat_msvc.exe" run "%OUT%\snap_msvc.bin" || exit /b 1
echo ==== run clang
"%OUT%\xplat_clang.exe" run "%OUT%\snap_clang.bin" || exit /b 1
echo ==== snapshot files
fc /b "%OUT%\snap_msvc.bin" "%OUT%\snap_clang.bin" >nul && echo snapshots identical || echo snapshots DIFFER
echo ==== resume clang from msvc snapshot
"%OUT%\xplat_clang.exe" resume "%OUT%\snap_msvc.bin" || exit /b 1
echo ==== resume msvc from clang snapshot
"%OUT%\xplat_msvc.exe" resume "%OUT%\snap_clang.bin" || exit /b 1
exit /b 0
