@echo off
rem Starts Webots with the simulated Ned2, using the Python in this folder (it has PyNiryo).
setlocal
set "HERE=%~dp0"
set "PATH=%HERE%python;%HERE%python\Scripts;%PATH%"
set "PYTHONDONTWRITEBYTECODE=1"

rem Webots R2027a keeps its program in msys64\ucrt64\bin, older versions in msys64\mingw64\bin.
set "WEBOTS="
for %%R in ("%WEBOTS_HOME%" "%ProgramFiles%\Webots" "%LOCALAPPDATA%\Programs\Webots") do (
  for %%B in (ucrt64 mingw64) do (
    if not defined WEBOTS if exist "%%~R\msys64\%%B\bin\webotsw.exe" set "WEBOTS=%%~R\msys64\%%B\bin\webotsw.exe"
  )
)
if not defined WEBOTS (
  echo Webots was not found on this computer.
  echo Install Webots R2027a from https://github.com/cyberbotics/webots/releases
  echo and start this file again.
  pause
  exit /b 1
)
set "WORLD=%~1"
if not defined WORLD set "WORLD=ned2.wbt"
rem "Start in the browser.bat" sets NED2_BROWSER: Webots runs without its window and the control panel opens by itself.
set "OPTIONS="
if defined NED2_BROWSER set "OPTIONS=--batch --minimize --no-rendering"
start "" "%WEBOTS%" %OPTIONS% "%HERE%worlds\%WORLD%"
