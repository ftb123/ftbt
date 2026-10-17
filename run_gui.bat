@echo off
chcp 65001 >nul
title J280 姿态控制系统 —— 实时图形化调参工作台
cd /d "%~dp0"

echo =======================================================================
echo   J280 姿态控制系统 (Furuta Pendulum) —— 实时闭环图形化调参工作台
echo   全国大学生嵌入式芯片与系统设计竞赛 · FPGA 创新设计赛道 · 选题一
echo =======================================================================
echo.

:: 1. 检查是否存在 .venv 虚拟环境
if exist ".venv\Scripts\python.exe" (
    set "PY_BIN=.venv\Scripts\python.exe"
    goto RUN_APP
)

:: 2. 检查全局 Python
where python >nul 2>nul
if %ERRORLEVEL% equ 0 (
    echo [INFO] 检测到系统 Python，正在自动检查/配置本地环境...
    python -m venv .venv
    if exist ".venv\Scripts\python.exe" (
        set "PY_BIN=.venv\Scripts\python.exe"
        echo [INFO] 正在为虚拟环境安装 pyserial 依赖...
        .venv\Scripts\pip install pyserial
        goto RUN_APP
    )
    set "PY_BIN=python"
    goto RUN_APP
)

echo [ERROR] 未找到 Python 环境！请先安装 Python 3.8+ 并添加至系统 PATH。
pause
exit /b 1

:RUN_APP
echo [INFO] 正在启动实时图形化调参上位机...
start "" "%PY_BIN%" tools\gui_tuner.py
exit /b 0
