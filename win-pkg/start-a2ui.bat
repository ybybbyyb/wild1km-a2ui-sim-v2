@echo off
setlocal
cd /d "%~dp0"

if /I "%~1"=="--lan" (
  set "A2UI_HOST=0.0.0.0"
  if not "%~2"=="" (
    set "A2UI_PORT=%~2"
  ) else (
    set "A2UI_PORT=5174"
  )
  echo Starting A2UI Terminal v2 with LAN access enabled on port %A2UI_PORT%...
  start "" "%~dp0A2UI-Terminal.exe" --host=0.0.0.0 --port=%A2UI_PORT%
  exit /b 0
)

start "" "%~dp0A2UI-Terminal.exe" %*
exit /b 0
