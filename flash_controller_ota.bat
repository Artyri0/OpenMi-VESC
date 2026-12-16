@echo off
setlocal
set "SCRIPT_DIR=%~dp0"
set "VENV=%SCRIPT_DIR%.venv"
set "FIRMWARE=%SCRIPT_DIR%firmware\m365_esc_openmi_baseline.xpkg"
if not exist "%FIRMWARE%" set "FIRMWARE=%SCRIPT_DIR%..\firmware\m365_esc_openmi_baseline.xpkg"
where py >nul 2>nul
if not errorlevel 1 (set "PY=py -3") else (
  where python >nul 2>nul
  if errorlevel 1 (echo Error: Python 3 is required. Install Python 3 and run this script again.& exit /b 1)
  set "PY=python"
)
if not exist "%VENV%\Scripts\python.exe" (
  echo Creating local Python environment...
  %PY% -m venv "%VENV%"
  if errorlevel 1 exit /b 1
)
"%VENV%\Scripts\python.exe" -c "import bleak" >nul 2>nul
if errorlevel 1 (
  echo Installing required Python package: bleak...
  "%VENV%\Scripts\python.exe" -m pip install bleak
  if errorlevel 1 exit /b 1
)
if not exist "%FIRMWARE%" (echo Error: firmware package not found: %FIRMWARE%& exit /b 1)
echo Starting controller BLE firmware update...
"%VENV%\Scripts\python.exe" "%SCRIPT_DIR%ota_flasher.py" flash "%FIRMWARE%" %1
exit /b %errorlevel%
