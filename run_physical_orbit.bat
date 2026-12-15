@echo off
setlocal
pushd "%~dp0" || exit /b 1
uv.exe run --locked python -m scripts.physical_orbit %*
set "result=%errorlevel%"
popd
if "%~1"=="" pause
exit /b %result%
