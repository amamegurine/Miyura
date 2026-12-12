@echo off
rem SPDX-FileCopyrightText: 2026 amamegurine
rem SPDX-License-Identifier: MPL-2.0
setlocal
set "ROOT=%~dp0.."
pushd "%ROOT%"
set "ROOT=%CD%"
popd
set "BUILD_DIR=%ROOT%\build\msvc"
if not "%MIYURA_BUILD_DIR%"=="" (
  pushd "%ROOT%"
  for %%I in ("%MIYURA_BUILD_DIR%") do set "BUILD_DIR=%%~fI"
  popd
)
set "REL=%BUILD_DIR%\Release"
echo [miyura] build directory: %BUILD_DIR%
set "PLUGIN=%ROOT%\hosts\ue5\MiyuraUE"
set "TP=%PLUGIN%\Source\ThirdParty\MiyuraRig"
set "PKG=%ROOT%\build\ue5_pkg\MiyuraUE"
if "%UE_ROOT%"=="" set "UE_ROOT=C:\Program Files\Epic Games\UE_5.8"

if not exist "%REL%\miyura.dll" (
  echo [miyura] %REL%\miyura.dll not found. Run tools\build.cmd first.
  exit /b 1
)
if not exist "%REL%\miyura.lib" (
  echo [miyura] %REL%\miyura.lib not found. Run tools\build.cmd first.
  exit /b 1
)

for %%D in ("%TP%\bin\Win64" "%TP%\lib\Win64" "%TP%\include\miyura_rig" "%PLUGIN%\Binaries\ThirdParty\MiyuraRig\Win64" "%PLUGIN%\Resources\Presets") do (
  if not exist "%%~D" mkdir "%%~D"
)
copy /Y "%REL%\miyura.dll" "%TP%\bin\Win64\" >nul || exit /b 1
copy /Y "%REL%\miyura.dll" "%PLUGIN%\Binaries\ThirdParty\MiyuraRig\Win64\" >nul || exit /b 1
copy /Y "%REL%\miyura.lib" "%TP%\lib\Win64\" >nul || exit /b 1
copy /Y "%ROOT%\rig\include\miyura_rig\miyura_rig.h" "%TP%\include\miyura_rig\" >nul || exit /b 1
copy /Y "%ROOT%\rig\presets\naming_rules.json" "%PLUGIN%\Resources\Presets\" >nul || exit /b 1
copy /Y "%ROOT%\rig\presets\default_presets.json" "%PLUGIN%\Resources\Presets\" >nul || exit /b 1
echo [miyura] staged third-party files into %PLUGIN%
if /I "%~1"=="stage" exit /b 0

set "UAT=%UE_ROOT%\Engine\Build\BatchFiles\RunUAT.bat"
if not exist "%UAT%" (
  echo [miyura] RunUAT.bat not found at "%UAT%".
  echo [miyura] Install Unreal Engine 5.8 or set UE_ROOT to an engine directory that contains Engine\Build\BatchFiles\RunUAT.bat.
  exit /b 2
)
echo [miyura] BuildPlugin started %DATE% %TIME%
call "%UAT%" BuildPlugin -Plugin="%PLUGIN%\MiyuraUE.uplugin" -Package="%PKG%" -TargetPlatforms=Win64 -VS2022
set "RC=%ERRORLEVEL%"
echo [miyura] BuildPlugin finished %DATE% %TIME% exit code %RC%
exit /b %RC%
