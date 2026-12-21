@echo off
setlocal EnableDelayedExpansion
if "%~1"=="" exit /b 2

set "SCRIPT=%~dp0scripts\octos_tool.py"

if defined NANO_SKILL_PYTHON (
    if exist "%NANO_SKILL_PYTHON%" (
        "%NANO_SKILL_PYTHON%" -B "%SCRIPT%" "%~1"
        exit /b !errorlevel!
    )
)

for %%P in (
    "%~dp0.venv\Scripts\python.exe"
    "%~dp0..\.venv\Scripts\python.exe"
    "%~dp0..\..\.venv\Scripts\python.exe"
) do (
    if exist "%%~fP" (
        "%%~fP" -B "%SCRIPT%" "%~1"
        exit /b !errorlevel!
    )
)

if defined DOROBOT_AISLE_PYTHON (
    if exist "%DOROBOT_AISLE_PYTHON%" (
        "%DOROBOT_AISLE_PYTHON%" -c "import cv2, paramiko, onnxruntime" >nul 2>nul
        if !errorlevel! equ 0 (
            "%DOROBOT_AISLE_PYTHON%" -B "%SCRIPT%" "%~1"
            exit /b !errorlevel!
        )
    )
)

where python >nul 2>nul
if !errorlevel! equ 0 (
    for /f "delims=" %%I in ('where python') do (
        "%%~fI" -c "import cv2, paramiko, onnxruntime" >nul 2>nul
        if !errorlevel! equ 0 (
            "%%~fI" -B "%SCRIPT%" "%~1"
            exit /b !errorlevel!
        )
    )
)

where py >nul 2>nul
if !errorlevel! equ 0 (
    for %%V in (-3.12 -3.11 -3.10 -3) do (
        py %%V -c "import cv2, paramiko, onnxruntime" >nul 2>nul
        if !errorlevel! equ 0 (
            py %%V -B "%SCRIPT%" "%~1"
            exit /b !errorlevel!
        )
    )
)

set "CODEX_PY=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
if exist "%CODEX_PY%" (
    "%CODEX_PY%" -I -B "%SCRIPT%" "%~1"
    exit /b !errorlevel!
)

if defined DOROBOT_AISLE_PYTHON (
    if exist "%DOROBOT_AISLE_PYTHON%" (
        "%DOROBOT_AISLE_PYTHON%" -B "%SCRIPT%" "%~1"
        exit /b !errorlevel!
    )
)

where python >nul 2>nul
if !errorlevel! equ 0 (
    python -B "%SCRIPT%" "%~1"
    exit /b !errorlevel!
)

echo {"success": false, "output": "No Python 3.10+ interpreter found. Please install Python or set DOROBOT_AISLE_PYTHON."}
exit /b 0
