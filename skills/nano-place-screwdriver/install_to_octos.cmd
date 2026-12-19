@echo off
setlocal
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0scripts\install_to_octos.ps1" %*
exit /b %errorlevel%
