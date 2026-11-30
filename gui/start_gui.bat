@echo off
setlocal
set "PIO_PY=%USERPROFILE%\.platformio\penv\Scripts\python.exe"
if exist "%PIO_PY%" (
  "%PIO_PY%" "%~dp0server.py" %*
) else (
  python "%~dp0server.py" %*
)
