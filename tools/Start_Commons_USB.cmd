@echo off
setlocal
set "PY=%USERPROFILE%\.platformio\penv\Scripts\python.exe"
if not exist "%PY%" set "PY=python"
"%PY%" "%~dp0commons_usb.py" COM5
if errorlevel 1 pause
