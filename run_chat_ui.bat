@echo off
setlocal
cd /d "%~dp0"
set "CHATPY=python"
if exist ".venv\Scripts\python.exe" set "CHATPY=.venv\Scripts\python.exe"
if exist "agent\.venv\Scripts\python.exe" set "CHATPY=agent\.venv\Scripts\python.exe"
"%CHATPY%" -c "import sys,tkinter,requests; assert sys.version_info >= (3,10)" >nul 2>&1
if errorlevel 1 (
  echo Can Python 3.10+, Tkinter va requests. Xem docs\chat_ui.md
  pause
  exit /b 1
)
"%CHATPY%" -m agent.chat_ui
if errorlevel 1 (
  pause
  exit /b 1
)
