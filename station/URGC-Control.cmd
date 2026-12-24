@echo off
setlocal EnableExtensions DisableDelayedExpansion
call "%~dp0URGC.cmd" glider-control
exit /b %errorlevel%
