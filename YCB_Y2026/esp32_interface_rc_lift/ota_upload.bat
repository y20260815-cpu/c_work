@echo off
setlocal EnableExtensions EnableDelayedExpansion

set "SCRIPT_DIR=%~dp0"
cd /d "%SCRIPT_DIR%"

set "PIO_CMD="
where pio >nul 2>nul
if %ERRORLEVEL%==0 set "PIO_CMD=pio"

if not defined PIO_CMD (
  where platformio >nul 2>nul
  if %ERRORLEVEL%==0 set "PIO_CMD=platformio"
)

if not defined PIO_CMD (
  if exist "%USERPROFILE%\.platformio\penv\Scripts\pio.exe" (
    set "PIO_CMD=%USERPROFILE%\.platformio\penv\Scripts\pio.exe"
  )
)

if not defined PIO_CMD (
  if exist "%USERPROFILE%\.platformio\penv\Scripts\platformio.exe" (
    set "PIO_CMD=%USERPROFILE%\.platformio\penv\Scripts\platformio.exe"
  )
)

if not defined PIO_CMD (
  echo [ERROR] PlatformIO command not found.
  echo         Checked PATH and %%USERPROFILE%%\.platformio\penv\Scripts.
  echo         Install PlatformIO CLI or open this project in a PlatformIO terminal.
  pause
  exit /b 1
)

set "OTA_IP="
set "OTA_HOST_IP="

if exist "config.ini" (
  for /f "tokens=1,* delims==" %%A in ('findstr /b /i "ip host_ip" "config.ini"') do (
    set "KEY=%%A"
    set "VALUE=%%B"
    set "KEY=!KEY: =!"
    set "VALUE=!VALUE: =!"
    if /i "!KEY!"=="ip" set "OTA_IP=!VALUE!"
    if /i "!KEY!"=="host_ip" set "OTA_HOST_IP=!VALUE!"
  )
)

echo === ESP32 OTA Upload ===
echo ENV      : esp32dev-ota
if defined OTA_IP echo TARGET   : %OTA_IP%
if defined OTA_HOST_IP echo HOST_IP  : %OTA_HOST_IP%
echo COMMAND  : "%PIO_CMD%" run -e esp32dev-ota -t upload %*
echo.

"%PIO_CMD%" run -e esp32dev-ota -t upload %*
set "RESULT=%ERRORLEVEL%"

echo.
if "%RESULT%"=="0" (
  echo [OK] OTA upload completed.
) else (
  echo [ERROR] OTA upload failed. Exit code: %RESULT%
)

pause
exit /b %RESULT%
