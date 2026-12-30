@echo off
setlocal EnableExtensions DisableDelayedExpansion
rem Start with preview only. Live takeover requires a separate local operator action.
set "SXGC_VEHICLE=auv2"
set "SXGC_CONTROL_ENABLED=0"
set "SXGC_DEVICE_LINK_ENABLED=1"
set "SXGC_GAMEPAD_ENABLED=1"
set "SXGC_AUV2_HOST=192.168.58.2"
set "SXGC_AUV2_ID=auv2-lab"
set "SXGC_AUV2_ORIGIN=live"
set "SXGC_AUV2_PORT=8810"
set "SXGC_AUV2_MANUAL_PORT=17882"
rem Fixed Windows XInput slot (0..3). Never follow a different pad after a disconnect.
set "SXGC_AUV2_PAD=0"
set "SXGC_AUV2_MANUAL=pad"
if not "%~1"=="" if /i not "%~1"=="pad" if /i not "%~1"=="sim" if /i not "%~1"=="off" (
    echo Usage: SXGC-AUV2.cmd [pad, sim or off]
    exit /b 2
)
if /i "%~1"=="sim" set "SXGC_AUV2_MANUAL=sim"
if /i "%~1"=="off" set "SXGC_AUV2_MANUAL=off"
call "%~dp0SXGC.cmd" auv2 power-button
exit /b %errorlevel%
