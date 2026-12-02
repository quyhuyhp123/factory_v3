@echo off
setlocal
cd /d "%~dp0"
python scripts\run_mujoco_sim.py %*
if errorlevel 1 (
  pause
  exit /b 1
)
