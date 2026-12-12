@echo off
setlocal EnableExtensions

set "ROOT=%~dp0.."
set "SCRIPT=%ROOT%\tools\ota_update.py"
set "FIRMWARE=%ROOT%\flash_bins\firmware.bin"
set "DIST=%ROOT%\dist"
set "BUILD=%ROOT%\.pyinstaller-build"

if not exist "%FIRMWARE%" (
  echo [ERROR] Firmware not found: %FIRMWARE%
  exit /b 1
)

where pyinstaller >nul 2>nul
if errorlevel 1 (
  echo [ERROR] PyInstaller is not installed.
  echo         Install it with: python -m pip install pyinstaller
  exit /b 1
)

pyinstaller --noconfirm --clean --onefile --windowed ^
  --name ota_update ^
  --distpath "%DIST%" ^
  --workpath "%BUILD%" ^
  --specpath "%BUILD%" ^
  --add-data "%FIRMWARE%;." ^
  "%SCRIPT%"

if errorlevel 1 exit /b 1

echo.
echo [OK] Created: %DIST%\ota_update.exe
endlocal
