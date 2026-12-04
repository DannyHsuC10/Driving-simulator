@echo off
setlocal
py -3 -B -c "import numpy, openpyxl" >nul 2>nul
if not errorlevel 1 (
    py -3 -B "%~dp0serve.py" %*
    goto done
)
python -B -c "import numpy, openpyxl" >nul 2>nul
if not errorlevel 1 (
    python -B "%~dp0serve.py" %*
    goto done
)
set "LP03_CODEX_PYTHON=%USERPROFILE%\.cache\codex-runtimes\codex-primary-runtime\dependencies\python\python.exe"
"%LP03_CODEX_PYTHON%" -B -c "import numpy, openpyxl" >nul 2>nul
if not errorlevel 1 (
    "%LP03_CODEX_PYTHON%" -B "%~dp0serve.py" %*
    goto done
)
echo Install Python 3.10+ and run: py -3 -m pip install -r "%~dp0requirements.txt"
pause
exit /b 1

:done
if errorlevel 1 (
    pause
    exit /b 1
)
