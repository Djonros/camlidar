@echo off
setlocal EnableExtensions

rem ============================================================
rem Camlidar license issuing wrapper (docs/monetization.md).
rem
rem Issues a signed .license file for a buyer:
rem   tools\make-license.bat <onetime|subscription> <device-code|none>
rem                          <issued|none> <expiry|none> <out-file>
rem
rem   <device-code>: 32 hex chars as sent by the buyer; dashes,
rem                  colons and spaces are ignored by license-tool.
rem   <issued>/<expiry>: unix seconds, YYYY-MM-DD (UTC), "now" or "none".
rem   "now" is expanded by this script into the host UTC unix time so
rem   the license records the actual issuing date.
rem
rem Requirements before first use:
rem   1. Build license-tool:  cmake --build build\win-x64 --target license-tool
rem   2. Put the production keys next to this script as
rem      license-pub.hex / license-priv.hex (gen-keypair once; the private
rem      key must never leave this machine; a copy also lives in the
rem      LICENSE_SIGNING_KEY GitHub secret).
rem ============================================================

set "SCRIPT_DIR=%~dp0"
set "TOOL=%SCRIPT_DIR%..\build\win-x64\tools\license-tool\license-tool.exe"

if not exist "%TOOL%" (
    echo error: license-tool.exe not found: %TOOL%
    echo build it first: cmake --build build\win-x64 --target license-tool
    exit /b 2
)

set "PUB=%SCRIPT_DIR%license-pub.hex"
set "PRIV=%SCRIPT_DIR%license-priv.hex"
if not exist "%PUB%" (
    echo error: public key not found: %PUB%
    exit /b 2
)
if not exist "%PRIV%" (
    echo error: private key not found: %PRIV%
    echo expected next to make-license.bat; never commit or copy it into the repo
    exit /b 2
)

if "%~5"=="" (
    echo usage: %~nx0 ^<onetime^|subscription^> ^<device-code^|none^> ^<issued^|none^> ^<expiry^|none^> ^<out-file^>
    echo   device-code: 32 hex chars, dashes/colons/spaces allowed
    echo   issued: unix seconds ^| YYYY-MM-DD ^| now ^| none
    echo   expiry: unix seconds ^| YYYY-MM-DD ^| now ^| none
    exit /b 2
)

set "PRODUCT=%~1"
set "DEVICE=%~2"
set "ISSUED=%~3"
set "EXPIRY=%~4"
set "OUT=%~5"

if /i "%ISSUED%"=="now" (
    for /f %%T in ('powershell -NoProfile -Command "[int][double]::Parse((Get-Date (Get-Date).ToUniversalTime() -UFormat %%s))"') do set "ISSUED=%%T"
)
if /i "%EXPIRY%"=="now" (
    for /f %%T in ('powershell -NoProfile -Command "[int][double]::Parse((Get-Date (Get-Date).ToUniversalTime() -UFormat %%s))"') do set "EXPIRY=%%T"
)

"%TOOL%" issue %PRODUCT% "%DEVICE%" %ISSUED% %EXPIRY% "%PUB%" "%PRIV%" "%OUT%"
set "RC=%ERRORLEVEL%"
if not "%RC%"=="0" (
    echo license issuing failed, exit code %RC%
    exit /b %RC%
)

echo.
echo Done. Email the file to the buyer: %OUT%
exit /b 0
