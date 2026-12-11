@echo off
setlocal
set "URGC_CONTROL_ENABLED=1"
call "%~dp0URGC.cmd"
exit /b %errorlevel%
