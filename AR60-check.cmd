@echo off
setlocal
pushd "%~dp0" || exit /b 1
echo AR60 - offline release check only. No server or robot connection.
git log -1 --format="%%h %%s" 2>nul
if not exist ".venv\Scripts\python.exe" (
  echo Python environment missing. See HANDOFF.md
  set "result=1"
  goto finish
)
".venv\Scripts\python.exe" scripts\check_ar60_release.py --with-sdk
set "result=%errorlevel%"
if not "%result%"=="0" (
  echo Release mismatch. Check HANDOFF.md before using the console.
  goto finish
)
echo Release ID
".venv\Scripts\python.exe" scripts\check_ar60_release.py --release-id
set "result=%errorlevel%"
:finish
popd
if /i not "%~1"=="--no-pause" pause
exit /b %result%
