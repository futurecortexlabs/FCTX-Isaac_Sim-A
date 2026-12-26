@echo off
setlocal

set "ISAAC_ROOT="

if defined ISAAC_PATH if exist "%ISAAC_PATH%\python.bat" set "ISAAC_ROOT=%ISAAC_PATH%"
if not defined ISAAC_ROOT if defined ISAACSIM_PATH if exist "%ISAACSIM_PATH%\python.bat" set "ISAAC_ROOT=%ISAACSIM_PATH%"
if not defined ISAAC_ROOT if exist "C:\isaacsim\python.bat" set "ISAAC_ROOT=C:\isaacsim"
if not defined ISAAC_ROOT if exist "%LOCALAPPDATA%\ov\pkg" (
    for /d %%D in ("%LOCALAPPDATA%\ov\pkg\isaac*") do (
        if exist "%%~fD\python.bat" set "ISAAC_ROOT=%%~fD"
    )
)

if not defined ISAAC_ROOT (
    echo [ERROR] Isaac Sim installation not found.
    echo Set ISAAC_PATH to your Isaac Sim folder, e.g.:
    echo   set "ISAAC_PATH=C:\isaacsim"
    exit /b 1
)

call "%ISAAC_ROOT%\python.bat" "%~dp0run_pick_and_place.py" %*
exit /b %ERRORLEVEL%
