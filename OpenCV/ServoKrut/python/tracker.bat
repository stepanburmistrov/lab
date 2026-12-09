@echo off
cd /d "%~dp0"
.venv\Scripts\python.exe tracker.py
if errorlevel 1 pause
