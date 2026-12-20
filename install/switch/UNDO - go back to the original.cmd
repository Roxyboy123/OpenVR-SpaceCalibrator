@echo off
title Space Calibrator
if not exist "%~dp0tools\switch.ps1" (
  echo Extract the whole zip first, then run this from the extracted folder.
  pause
  exit /b 1
)
set "PS=%SystemRoot%\System32\WindowsPowerShell\v1.0\powershell.exe"
if not exist "%PS%" set "PS=powershell.exe"
"%PS%" -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\switch.ps1" -To Original
set "RESULT=%errorlevel%"
if "%RESULT%"=="0" goto end
if "%RESULT%"=="2" goto end
echo.
echo ============================================================
echo   IT DIDN'T WORK
echo ============================================================
echo.
echo Windows didn't let this run. Nothing was changed.
echo You can still do it by hand. The steps are in READ ME FIRST.
:end
echo.
pause
exit /b %RESULT%
