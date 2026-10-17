@echo off
cd /d "%~dp0"
title J280 Furuta Pendulum HIL GUI Tuner

set "PY_EXE="
if exist ".venv\Scripts\python.exe" (
    set "PY_EXE=.venv\Scripts\python.exe"
    goto :LAUNCH
)

where python >nul 2>nul
if %ERRORLEVEL% equ 0 (
    set "PY_EXE=python"
    goto :LAUNCH
)

echo [ERROR] Python not found! Please install Python 3.8+ and add it to PATH.
pause
exit /b 1

:LAUNCH
echo [INFO] Starting J280 GUI Tuner with %PY_EXE%...
"%PY_EXE%" tools\gui_tuner.py
if %ERRORLEVEL% neq 0 (
    echo.
    echo [ERROR] Application exited with error code %ERRORLEVEL%.
    pause
)
exit /b %ERRORLEVEL%
