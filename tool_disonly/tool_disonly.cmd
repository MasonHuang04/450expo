@echo off
setlocal
cd /d "%~dp0"
set "DISONLY_PYTHON=python"
if exist "..\..\tools\rx_waveform\.venv\Scripts\python.exe" set "DISONLY_PYTHON=..\..\tools\rx_waveform\.venv\Scripts\python.exe"
if exist "..\tools\rx_waveform\.venv\Scripts\python.exe" set "DISONLY_PYTHON=..\tools\rx_waveform\.venv\Scripts\python.exe"
if exist ".venv\Scripts\python.exe" set "DISONLY_PYTHON=.venv\Scripts\python.exe"
"%DISONLY_PYTHON%" -B rx_viewer.py %*
if errorlevel 1 (
  echo.
  echo Check the Python environment: pyserial and numpy are required.
  pause
  exit /b 1
)
