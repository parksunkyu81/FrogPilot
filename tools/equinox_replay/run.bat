@echo off
rem Opens the Equinox replay. EQUINOX_PYTHON can name another python.exe.
chcp 65001 >nul
cd /d "%~dp0"
set "PY=%EQUINOX_PYTHON%"
if not defined PY for /d %%D in ("%LOCALAPPDATA%\Programs\Python\Python3*") do if exist "%%D\python.exe" set "PY=%%D\python.exe"
if not defined PY for %%P in (python.exe) do set "PY=%%~$PATH:P"
if not defined PY (
  echo Python is not installed.
  pause
  exit /b 1
)
set PYTHONUTF8=1
"%PY%" start.py %*
if errorlevel 1 pause
