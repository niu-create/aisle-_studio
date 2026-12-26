@echo off
setlocal
set "BASE=%~dp0"
set "DOROBOT_STUDIO_SOURCE_ROOT=%BASE%."
set "DOROBOT_DORA_PYTHON=%BASE%.venv-aisle\Scripts\python.exe"
set "DOROBOT_DORA_BIN=%BASE%.venv-aisle\Scripts\dora.exe"
set "PATH=%BASE%.venv-aisle\Scripts;%PATH%"
set "PYTHONUTF8=1"
if not defined OCTOS_HOME if exist "%BASE%..\octos\runtime-state\" set "OCTOS_HOME=%BASE%..\octos\runtime-state"
if not defined AISLE_OCTOS_BIN if exist "%BASE%..\octos\runtime-v2.1.0-rc.1\octos.exe" set "AISLE_OCTOS_BIN=%BASE%..\octos\runtime-v2.1.0-rc.1\octos.exe"
set "DOROBOT_AISLE_ROOT=%BASE%..\aisle-workbench-runtime"
set "DOROBOT_AISLE_PYTHON=%BASE%.venv-aisle\Scripts\python.exe"
set "DOROBOT_STUDIO_STATE_DIR=%BASE%.state"
set "CODEX_RESOURCES=%ProgramFiles%\WindowsApps\OpenAI.Codex_26.1120.6357.0_x64__2p2nqsd0c76g0\app\resources"
if not exist "%CODEX_RESOURCES%\codex.exe" for /f "usebackq delims=" %%P in (`powershell.exe -NoProfile -Command "$p = Get-AppxPackage -Name OpenAI.Codex -ErrorAction SilentlyContinue | Select-Object -First 1 -ExpandProperty InstallLocation; if ($p) { Join-Path $p 'app\resources' }"`) do set "CODEX_RESOURCES=%%P"
if exist "%CODEX_RESOURCES%\codex.exe" set "PATH=%CODEX_RESOURCES%;%PATH%"
cd /d "%BASE%"
if exist "%BASE%skills\nano-place-screwdriver\install_to_octos.cmd" call "%BASE%skills\nano-place-screwdriver\install_to_octos.cmd" -Silent
if exist "%BASE%skills\nano-cup-to-drawer\install_to_octos.cmd" call "%BASE%skills\nano-cup-to-drawer\install_to_octos.cmd" -Silent
if not exist "%BASE%app\aisle-studio.exe" (echo AISLE Studio executable is missing & pause & exit /b 1)
if not exist "%DOROBOT_AISLE_PYTHON%" (echo AISLE Python environment is missing & pause & exit /b 1)
start "AISLE Studio" "%BASE%app\aisle-studio.exe"
