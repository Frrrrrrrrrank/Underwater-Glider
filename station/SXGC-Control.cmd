@echo off
setlocal EnableExtensions DisableDelayedExpansion
call "%~dp0SXGC.cmd" glider-control
exit /b %errorlevel%
