@echo off
setlocal
cd /d "%~dp0"
if not exist "%~dp0.venv\Scripts\pythonw.exe" (
    echo URGC: Project Python was not found.
    echo Expected: %~dp0.venv\Scripts\pythonw.exe
    echo Create the station .venv and install groundstation\requirements.txt first.
    pause
    exit /b 1
)
start "URGC" "%~dp0.venv\Scripts\pythonw.exe" -B -m groundstation.launcher
if errorlevel 1 (
    echo URGC could not start. Check the project Python installation.
    pause
    exit /b 1
)
exit /b 0
