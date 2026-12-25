@echo off
setlocal EnableExtensions DisableDelayedExpansion
rem Start with preview only. Live takeover requires a separate local operator action.
set "URGC_VEHICLE=auv2"
set "URGC_CONTROL_ENABLED=0"
set "URGC_DEVICE_LINK_ENABLED=1"
set "URGC_GAMEPAD_ENABLED=1"
set "URGC_AUV2_HOST=192.168.58.2"
set "URGC_AUV2_ID=auv2-lab"
set "URGC_AUV2_ORIGIN=live"
set "URGC_AUV2_PORT=8810"
set "URGC_AUV2_MANUAL_PORT=17882"
rem Fixed Windows XInput slot (0..3). Never follow a different pad after a disconnect.
set "URGC_AUV2_PAD=0"
set "URGC_AUV2_MANUAL=pad"
if not "%~1"=="" if /i not "%~1"=="pad" if /i not "%~1"=="sim" if /i not "%~1"=="off" (
    echo Usage: URGC-AUV2.cmd [pad, sim or off]
    exit /b 2
)
if /i "%~1"=="sim" set "URGC_AUV2_MANUAL=sim"
if /i "%~1"=="off" set "URGC_AUV2_MANUAL=off"
call "%~dp0URGC.cmd" auv2 power-button
exit /b %errorlevel%
