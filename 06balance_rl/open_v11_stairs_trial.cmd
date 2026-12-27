@echo off
call "%~dp0open_simulation_v11.cmd" --course T --chain-test %*
exit /b %errorlevel%
