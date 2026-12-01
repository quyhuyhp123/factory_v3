@echo off
powershell.exe -NoProfile -File "%~dp0scripts\run_sim.ps1" %*
exit /b %errorlevel%
