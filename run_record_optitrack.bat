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
uv.exe run --locked --extra trajectory python examples\optitrack\record_optitrack.py
set "result=%errorlevel%"
popd
pause
exit /b %result%
