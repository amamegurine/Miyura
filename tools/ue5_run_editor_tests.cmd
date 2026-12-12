@echo off
rem SPDX-FileCopyrightText: 2026 amamegurine
rem SPDX-License-Identifier: MPL-2.0
setlocal
set "ROOT=%~dp0.."
pushd "%ROOT%"
set "ROOT=%CD%"
popd
if "%UE_ROOT%"=="" set "UE_ROOT=C:\Program Files\Epic Games\UE_5.8"
set "OUT=%ROOT%\build\ue5_test"
set "ASSETS=%OUT%\assets"
set "PROJ=%OUT%\MiyuraTest"
set "REPORT=%OUT%\report.txt"
set "T0=%TIME%"
if not exist "%OUT%" mkdir "%OUT%"
if exist "%REPORT%" del "%REPORT%"
if exist "%OUT%\automation" rmdir /s /q "%OUT%\automation"

if /I "%~1"=="skipfbx" goto :fbx_done
if /I "%~2"=="skipfbx" goto :fbx_done
echo [miyura] 1/4 generating FBX with Blender
if not exist "%ASSETS%" mkdir "%ASSETS%"
if not exist "%OUT%\blender_home\tmp" mkdir "%OUT%\blender_home\tmp"
if "%BLENDER_EXE%"=="" (echo [miyura] set BLENDER_EXE to blender.exe & exit /b 11)
set "SAVE_TEMP=%TEMP%"
set "BLENDER_USER_RESOURCE_PATH=%OUT%\blender_home"
set "BLENDER_USER_CONFIG=%OUT%\blender_home\config"
set "BLENDER_USER_SCRIPTS=%OUT%\blender_home\scripts"
set "BLENDER_USER_EXTENSIONS=%OUT%\blender_home\extensions"
set "TEMP=%OUT%\blender_home\tmp"
set "TMP=%OUT%\blender_home\tmp"
"%BLENDER_EXE%" --background --factory-startup --python "%ROOT%\tools\ue5_make_test_fbx.py" -- "%ASSETS%" > "%OUT%\blender.log" 2>&1
if errorlevel 1 (echo [miyura] Blender failed, see %OUT%\blender.log & exit /b 11)
if not exist "%ASSETS%\TestChar.fbx" (echo [miyura] FBX missing & exit /b 12)
set "TEMP=%SAVE_TEMP%"
set "TMP=%SAVE_TEMP%"
:fbx_done

if /I "%~1"=="skipbuild" goto :build_done
if /I "%~2"=="skipbuild" goto :build_done
echo [miyura] 2/4 staging plugin and building test project
call "%ROOT%\tools\build_ue5_plugin.cmd" stage
if errorlevel 1 exit /b 21
if not exist "%PROJ%\Source" mkdir "%PROJ%\Source"
robocopy "%ROOT%\hosts\ue5\TestProject" "%PROJ%" /E /NFL /NDL /NJH /NJS /NP >nul
if errorlevel 8 exit /b 22
robocopy "%ROOT%\hosts\ue5\MiyuraUE" "%PROJ%\Plugins\MiyuraUE" /MIR /XD Intermediate "%ROOT%\hosts\ue5\MiyuraUE\Binaries\Win64" /NFL /NDL /NJH /NJS /NP >nul
if errorlevel 8 exit /b 23
call "%UE_ROOT%\Engine\Build\BatchFiles\Build.bat" MiyuraTestEditor Win64 Development -Project="%PROJ%\MiyuraTest.uproject" -WaitMutex -NoHotReload > "%OUT%\build.log" 2>&1
if errorlevel 1 (echo [miyura] UBT build failed, see %OUT%\build.log & exit /b 24)
:build_done

echo [miyura] 3/4 running automation tests
"%UE_ROOT%\Engine\Binaries\Win64\UnrealEditor-Cmd.exe" "%PROJ%\MiyuraTest.uproject" -MiyuraAssets="%ASSETS%" -ExecCmds="Automation RunTests Miyura; Quit" -ReportExportPath="%OUT%\automation" -TestExit="Automation Test Queue Empty" -unattended -nullrhi -nosplash -NoSound -NoSourceControl -log -abslog="%OUT%\editor.log" > "%OUT%\editor_stdout.log" 2>&1
set "EDRC=%ERRORLEVEL%"
echo [miyura] editor exit code %EDRC%

echo [miyura] 4/4 summarizing
python "%ROOT%\tools\ue5_summarize_report.py" "%OUT%\automation" "%OUT%\editor.log" "%REPORT%"
set "RC=%ERRORLEVEL%"
echo [miyura] started %T0% finished %TIME% result code %RC% (editor %EDRC%)
exit /b %RC%
