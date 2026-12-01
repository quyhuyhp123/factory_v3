@echo off
powershell.exe -NoProfile -File "D:\agent_unitree\scripts\run_sim.ps1" %*
exit /b %errorlevel%
