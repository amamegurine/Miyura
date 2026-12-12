@echo off
rem SPDX-FileCopyrightText: 2026 amamegurine
rem SPDX-License-Identifier: MPL-2.0
rem Usage: tools\build.cmd [msvc or clang] [Release or Debug]
rem Configure, build and run all tests inside a Visual Studio 2022 developer environment.
setlocal
set TC=%1
if "%TC%"=="" set TC=msvc
set CFG=%2
if "%CFG%"=="" set CFG=Release
set BD=%3
if "%BD%"=="" set BD=build\%TC%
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
if "%TC%"=="clang" (
  set "PATH=%VSDIR%\VC\Tools\Llvm\x64\bin;%PATH%"
  cmake -S . -B %BD% -G Ninja -DCMAKE_C_COMPILER=clang-cl -DCMAKE_CXX_COMPILER=clang-cl -DCMAKE_BUILD_TYPE=%CFG% || exit /b 1
  cmake --build %BD% || exit /b 1
  ctest --test-dir %BD% --output-on-failure || exit /b 1
) else (
  cmake -S . -B %BD% -G "Visual Studio 17 2022" -A x64 || exit /b 1
  cmake --build %BD% --config %CFG% || exit /b 1
  ctest --test-dir %BD% -C %CFG% --output-on-failure || exit /b 1
)
exit /b 0
