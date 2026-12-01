@echo off
setlocal
if not defined ISAAC_SIM_ROOT set "ISAAC_SIM_ROOT=C:\isaacsim"
set "PYTHONEXE=%ISAAC_SIM_ROOT%\kit\python\python.exe"
set "DEFAULT_MODE="
if "%~1"=="" set "DEFAULT_MODE=--gui"
call "%ISAAC_SIM_ROOT%\python.bat" "%~dp0scripts\run_company.py" %DEFAULT_MODE% %*
exit /b %errorlevel%

