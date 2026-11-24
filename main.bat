@echo off
setlocal
chcp 65001 >nul
cd /d "%~dp0"

set PYTHONDONTWRITEBYTECODE=1

if not exist "venv\Scripts\python.exe" (
    echo [HATA] Sanal ortam bulunamadi: venv\Scripts\python.exe
    echo        Once 'setup_env.bat' betigini calistirin.
    if not defined CI pause
    exit /b 1
)

echo SELF-BALANCING ROBOT // [M]:PID/LQI  [O]:DOB  [H]:IR-HOMING
venv\Scripts\python.exe robot_launcher.py %*
echo SELF-BALANCING ROBOT // DEACTIVATED
endlocal

