@echo off
setlocal
pushd "%~dp0"
if errorlevel 1 exit /b 1
chcp 65001 >nul

if exist ".venv\Scripts\python.exe" (
    ".venv\Scripts\python.exe" -B -X utf8 -u scripts\reproduce.py %*
    goto done
)
py -3.11 -V >nul 2>&1
if not errorlevel 1 (
    py -3.11 -B -X utf8 -u scripts\reproduce.py %*
    goto done
)
python -V >nul 2>&1
if not errorlevel 1 (
    python -B -X utf8 -u scripts\reproduce.py %*
    goto done
)
py -3 -V >nul 2>&1
if not errorlevel 1 (
    py -3 -B -X utf8 -u scripts\reproduce.py %*
    goto done
)
echo Install Python 3.10-3.13 for Windows x64, then try again.
set "rc=1"
goto finish
:done
set "rc=%errorlevel%"
:finish
popd
if "%~1"=="" pause
exit /b %rc%
