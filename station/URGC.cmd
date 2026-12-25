@echo off
setlocal EnableExtensions DisableDelayedExpansion
cd /d "%~dp0" || exit /b 1
rem Each entry selects its own vehicle and permissions, even in an existing shell.
set "URGC_CONTROL_ENABLED=0"
set "URGC_AUV2_POWER_BUTTON=0"
set "URGC_VEHICLE=glider"
if /i "%~1"=="glider-control" set "URGC_CONTROL_ENABLED=1"
if /i "%~1"=="auv2" (
    set "URGC_VEHICLE=auv2"
    rem Only the dedicated shortcut may select a local hand controller or a demo.
    if not "%URGC_AUV2_MANUAL%"=="pad" if not "%URGC_AUV2_MANUAL%"=="sim" set "URGC_AUV2_MANUAL=off"
    if /i "%~2"=="power-button" if "%URGC_AUV2_MANUAL%"=="pad" set "URGC_AUV2_POWER_BUTTON=1"
)
if not exist "%~dp0.venv\Scripts\pythonw.exe" (
    echo URGC: Project Python was not found.
    echo Expected: "%~dp0.venv\Scripts\pythonw.exe"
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
