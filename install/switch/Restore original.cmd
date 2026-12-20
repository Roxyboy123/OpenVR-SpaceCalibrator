@echo off
title Space Calibrator
if not exist "%~dp0tools\switch.ps1" (
  echo Extract the whole zip first, then run this from the extracted folder.
  pause
  exit /b 1
)
powershell.exe -NoProfile -ExecutionPolicy Bypass -File "%~dp0tools\switch.ps1" -To Original
echo.
pause
