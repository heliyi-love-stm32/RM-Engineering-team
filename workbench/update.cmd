@echo off
python "%~dp0build.py" %*
if errorlevel 1 (
 pause
 exit /b 1
)
start "" "%~dp0index.html"
