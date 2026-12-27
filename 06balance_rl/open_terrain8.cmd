@echo off
setlocal
cd /d "%~dp0"
set "PY=D:\StackForce\SimReady\training-data\environments\mjlab-1.6.0-cuda\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" -B -X utf8 rl\end_to_end\explore_terrain8.py %*
if errorlevel 1 (
    if "%~1"=="" pause
    exit /b 1
)
