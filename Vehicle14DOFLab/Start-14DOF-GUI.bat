@echo off
setlocal
set "VEHICLE_DRIVE_PYTHON="
call :probe "%~dp0.venv\Scripts\python.exe"
call :probe "%~dp0..\.venv\Scripts\python.exe"
call :probe "%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
call :probe py -3
call :probe python
if not defined VEHICLE_DRIVE_PYTHON (
    echo Python 3.10 or newer, Tkinter, NumPy and VTK are required.
    echo Install dependencies with: py -3 -m pip install -r "%~dp0requirements.txt"
    pause
    exit /b 1
)
%VEHICLE_DRIVE_PYTHON% -B -X utf8 "%~dp0run.py" %*
set "VEHICLE_DRIVE_EXIT=%ERRORLEVEL%"
if not "%VEHICLE_DRIVE_EXIT%"=="0" pause
exit /b %VEHICLE_DRIVE_EXIT%

:probe
if defined VEHICLE_DRIVE_PYTHON exit /b 0
%* -B -c "import importlib.util, sys, numpy, tkinter; sys.exit(sys.version_info < (3, 10) or importlib.util.find_spec('vtkmodules') is None)" >nul 2>&1
if not errorlevel 1 set "VEHICLE_DRIVE_PYTHON=%*"
exit /b 0
