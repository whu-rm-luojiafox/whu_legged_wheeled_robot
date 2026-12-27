@echo off
setlocal
cd /d "%~dp0"
set "PY=D:\StackForce\SimReady\training-data\environments\mjlab-1.6.0-cuda\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" -X utf8 rl\end_to_end\explore.py %*
if errorlevel 1 pause
