@echo off
cd /d "%~dp0"
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0setup_deps.ps1"
if errorlevel 1 (
  echo.
  echo Download failed. Check your internet connection and try again.
)
pause
