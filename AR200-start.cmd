@echo off
setlocal
pushd "%~dp0" || exit /b 1
chcp 65001 >nul
".venv\Scripts\python.exe" -I -X utf8 scripts\ar200_console.py --manual
set "result=%errorlevel%"
popd
pause
exit /b %result%
