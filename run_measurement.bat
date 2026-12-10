@echo off
setlocal
pushd "%~dp0" || exit /b 1
where uv.exe >nul 2>&1
if errorlevel 1 (
    echo uv was not found on PATH. Install uv and reopen the terminal. >&2
    popd
    pause
    exit /b 1
)
uv.exe run --locked python measurement.py
set "result=%errorlevel%"
popd
if not "%result%"=="0" pause
exit /b %result%
