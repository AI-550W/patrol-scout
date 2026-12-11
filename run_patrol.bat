@echo off
chcp 65001 >nul
cd /d "%~dp0"
where python >nul 2>nul
if errorlevel 1 (
  echo [ERROR] Python not found in PATH. Install Python 3.9+ first.
  pause
  exit /b 1
)
python patrol.py --offline
pause
