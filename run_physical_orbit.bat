@echo off
setlocal
pushd "%~dp0" || exit /b 1
if not "%~1"=="" goto args
choice /c 123456 /m "1 Plan brez povezave, 2 Preveri na tleh, 3 Posnetek na tleh za kalibracijo, 4 LET osnovni oblet, 5 LET izboljsani oblet, 6 Izhod"
if errorlevel 6 goto done
if errorlevel 5 goto improved
if errorlevel 4 goto flight
if errorlevel 3 goto record
if errorlevel 2 goto ground
uv.exe run --locked python -m scripts.flight.physical_orbit plan
goto done
:ground
uv.exe run --locked python -m scripts.flight.physical_orbit preflight --physical
goto done
:record
uv.exe run --locked python -m scripts.flight.physical_orbit record --physical
goto done
:flight
uv.exe run --locked python -m scripts.flight.physical_orbit fly --physical
goto done
:improved
uv.exe run --locked python -m scripts.flight.physical_orbit fly --physical --strategy improved
goto done
:args
uv.exe run --locked python -m scripts.flight.physical_orbit %*
:done
set "result=%errorlevel%"
popd
if "%~1"=="" pause
exit /b %result%
