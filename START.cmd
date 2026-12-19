@echo off
setlocal DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
if exist "runtime\python.exe" goto ready
echo Preparing the portable runtime. Source checkouts need internet once.
"%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe" -NoProfile -ExecutionPolicy Bypass -File "windows\prepare.ps1"
if errorlevel 1 goto fail
:ready
set "PATH=%CD%\runtime;%SystemRoot%\System32;%SystemRoot%"
if not "%~1"=="" goto cli
if not exist "runtime\pythonw.exe" goto fail
start "" "runtime\pythonw.exe" -B -X utf8 -u "windows\launcher.py" --gui
if errorlevel 1 goto fail
popd
exit /b 0
:cli
"runtime\python.exe" -B -X utf8 -u "windows\launcher.py" %*
set "rc=%errorlevel%"
if "%rc%"=="0" goto done
if not "%~1"=="" goto done
:fail
echo Startup failed. Extract the entire portable ZIP to a writable folder.
set "rc=1"
pause
:done
popd
exit /b %rc%
