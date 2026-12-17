@echo off
setlocal
pushd "%~dp0" || exit /b 1
if not "%~1"=="" goto args
choice /c 1234 /m "1 Plan brez povezave, 2 Preveri na tleh, 3 Fizicni oblet, 4 Izhod"
if errorlevel 4 goto done
if errorlevel 3 goto flight
if errorlevel 2 goto ground
uv.exe run --locked python -m scripts.flight.physical_orbit plan
goto done
:ground
uv.exe run --locked python -m scripts.flight.physical_orbit preflight --physical
goto done
:flight
uv.exe run --locked python -m scripts.flight.physical_orbit fly --physical
goto done
:args
uv.exe run --locked python -m scripts.flight.physical_orbit %*
:done
set "result=%errorlevel%"
popd
if "%~1"=="" pause
exit /b %result%
