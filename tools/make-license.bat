@echo off
rem Camlidar license issuing launcher (docs/monetization.md).
rem Thin wrapper around make-license.ps1 so the interactive wizard works
rem on double-click and the 5-argument CLI form keeps working unchanged:
rem   make-license.bat <onetime|subscription> <device-code|none>
rem                    <issued|none> <expiry|none> <out-file>
powershell -NoProfile -ExecutionPolicy Bypass -File "%~dp0make-license.ps1" %*
exit /b %ERRORLEVEL%
