@echo off
setlocal
if "%~1"=="" exit /b 2
"%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe" -I -B "%~dp0scripts\octos_tool.py" "%~1"
