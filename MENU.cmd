@echo off
setlocal DisableDelayedExpansion
pushd "%~dp0" || exit /b 1
call START.cmd --menu
popd
