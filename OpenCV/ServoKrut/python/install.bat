@echo off
cd /d "%~dp0"
py -3.12 -m venv .venv || goto fail
.venv\Scripts\python.exe -m pip install -r requirements.txt || goto fail
.venv\Scripts\python.exe -m pip check || goto fail
echo Ready. Open color.bat or another mode launcher.
pause
exit /b 0
:fail
echo Installation failed. Check Python 3.12 x64 and Internet connection.
pause
exit /b 1
