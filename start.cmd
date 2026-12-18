@echo off
setlocal
cd /d "%~dp0"
if exist "%~dp0bin\A3_Collision.exe" (
    start "" /D "%~dp0bin" "%~dp0bin\A3_Collision.exe"
    exit /b 0
)
if not exist "%~dp0.venv\Scripts\python.exe" (
    echo Follow the source setup in README.md, or download the Windows package from GitHub Releases.
    pause
    exit /b 1
)
"%~dp0.venv\Scripts\python.exe" -B -X utf8 "%~dp0src\A3_USB_Downlink.pyw"
if errorlevel 1 pause
