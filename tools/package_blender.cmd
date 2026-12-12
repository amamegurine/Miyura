@echo off
rem SPDX-FileCopyrightText: 2026 amamegurine
rem SPDX-License-Identifier: MPL-2.0
setlocal
cd /d "%~dp0\.."
python -X utf8 tools\package_blender.py %*
exit /b %errorlevel%
