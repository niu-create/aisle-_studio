@echo off
setlocal
if "%~1"=="" exit /b 2
set "PY_EXE=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
if not exist "%PY_EXE%" if defined DOROBOT_AISLE_PYTHON if exist "%DOROBOT_AISLE_PYTHON%" set "PY_EXE=%DOROBOT_AISLE_PYTHON%"
if not exist "%PY_EXE%" if exist "%~dp0..\..\.venv-aisle\Scripts\python.exe" set "PY_EXE=%~dp0..\..\.venv-aisle\Scripts\python.exe"
if not exist "%PY_EXE%" set "PY_EXE=python"
"%PY_EXE%" -I -B "%~dp0scripts\octos_tool.py" "%~1"
