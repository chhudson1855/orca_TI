@echo off
setlocal
powershell.exe -NoLogo -NoProfile -ExecutionPolicy Bypass -File "%~dp0launch.ps1" -M2MovedFromM1 %*
set "launcher_result=%errorlevel%"
if "%~1"=="" pause
exit /b %launcher_result%
