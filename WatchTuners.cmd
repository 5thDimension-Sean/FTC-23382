@echo off
cd /d "%~dp0"
python -B tools\watch_tuners.py
if errorlevel 1 pause
