@echo off
chcp 65001 >nul
setlocal
rem 智慧餐厅系统 实验环境一键启动入口
rem 用法: 启动课程实验环境.cmd [-Services] [-Unity] [-VM]
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0启动课程实验环境.ps1" %*
echo.
pause
