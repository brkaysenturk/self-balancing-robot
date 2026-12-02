@echo off
setlocal enabledelayedexpansion
chcp 65001 >nul
set PYTHONDONTWRITEBYTECODE=1
cd /d "%~dp0"

set "PY_CMD=python"
if exist "..\venv\Scripts\python.exe" (
    "..\venv\Scripts\python.exe" -B -m platformio --version >nul 2>&1
    if !errorlevel! equ 0 set "PY_CMD=..\venv\Scripts\python.exe"
)

%PY_CMD% -B -m platformio --version >nul 2>&1
if errorlevel 1 (
    echo [HATA] PlatformIO bulunamadi!
    echo Kurmak icin: python -m pip install platformio
    if not defined CI pause
    exit /b 1
)

:MENU
cls
echo ================================================================
echo   YTU CDTP - ESP32 DONANIM BILESEN TESTI (component_test)
echo ================================================================
echo   [1] Derle, ESP32'ye Yukle ve Seri Monitoru Ac
echo   [2] Sadece Seri Monitoru Ac (115200 baud)
echo   [3] Sadece Kodu Derle (Build)
echo   [4] Bagli COM Portlarini Listele
echo   [0] Cikis
echo ================================================================
set /p "SECIM=Seciminiz (0-4): "

if "%SECIM%"=="1" goto UPLOAD_AND_MONITOR
if "%SECIM%"=="2" goto MONITOR_ONLY
if "%SECIM%"=="3" goto BUILD_ONLY
if "%SECIM%"=="4" goto LIST_PORTS
if "%SECIM%"=="0" exit /b 0
goto MENU

:UPLOAD_AND_MONITOR
echo.
echo [1/2] Derleniyor ve ESP32'ye yukleniyor...
%PY_CMD% -B -m platformio run -t upload
if errorlevel 1 (
    echo.
    echo [HATA] Yukleme basarisiz! ESP32 kablosunu ve COM portunu kontrol edin.
    if not defined CI pause
    goto MENU
)
echo.
echo [2/2] Seri Monitor aciliyor (Cikmak icin Ctrl+C)...
echo.
%PY_CMD% -B -m platformio device monitor -b 115200
if not defined CI pause
goto MENU

:MONITOR_ONLY
echo.
echo Seri Monitor aciliyor (Cikmak icin Ctrl+C)...
echo.
%PY_CMD% -B -m platformio device monitor -b 115200
if not defined CI pause
goto MENU

:BUILD_ONLY
echo.
echo Derleniyor...
%PY_CMD% -B -m platformio run
echo.
if not defined CI pause
goto MENU

:LIST_PORTS
echo.
%PY_CMD% -B -m platformio device list
echo.
if not defined CI pause
goto MENU
