@echo off
setlocal
cd /d "%~dp0"
set "SIMULATOR_PYTHON=python"
if exist "%~dp0.venv\Scripts\python.exe" set "SIMULATOR_PYTHON=%~dp0.venv\Scripts\python.exe"
if "%~1"=="" (
 "%SIMULATOR_PYTHON%" thesis\scripts\interactive_scenario.py --scenario thesis\seminar\scenarios\seminar_live_55.json
) else (
 "%SIMULATOR_PYTHON%" thesis\scripts\interactive_scenario.py --scenario "%~f1"
)
if errorlevel 1 pause
