@echo off
setlocal
call "%~dp0open_simulation_v71.cmd" --course "=" %*
if errorlevel 1 exit /b 1
