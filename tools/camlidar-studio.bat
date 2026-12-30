@echo off
rem Camlidar Studio drag&drop wrapper: drop a .cmlscan onto this file in
rem Explorer and the processed results open when the run finishes.
rem Requires python on PATH; COLMAP and OpenMVS on PATH (or edit the paths
rem in the set lines below).

set PYTHON=
for /f "delims=" %%p in ('where python 2^>nul') do (set "PYTHON=%%p" & goto :have)
echo python not found on PATH - install Python 3.10+ from https://python.org
pause
exit /b 1

:have
set SCRIPTDIR=%~dp0
set COLMAP_BIN=
set OPENMVS_BIN=

"%PYTHON%" "%SCRIPTDIR%camlidar_studio.py" process %*
set RC=%ERRORLEVEL%
echo.
if %RC% EQU 0 (
  echo Done. Results are in results\ - this window can be closed.
) else (
  echo Processing FAILED ^(rc=%RC%^). Read the log lines above.
)
pause
exit /b %RC%
