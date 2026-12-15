@echo off
rem Starts Webots with the simulated Ned2, using the Python in this folder (it has PyNiryo).
setlocal
set "HERE=%~dp0"
set "PATH=%HERE%python;%HERE%python\Scripts;%PATH%"
set "PYTHONDONTWRITEBYTECODE=1"

set "WEBOTS=%WEBOTS_HOME%\msys64\mingw64\bin\webotsw.exe"
if not exist "%WEBOTS%" set "WEBOTS=%ProgramFiles%\Webots\msys64\mingw64\bin\webotsw.exe"
if not exist "%WEBOTS%" set "WEBOTS=%LOCALAPPDATA%\Programs\Webots\msys64\mingw64\bin\webotsw.exe"
if not exist "%WEBOTS%" (
  echo Webots was not found on this computer.
  echo Install Webots R2027a from https://github.com/cyberbotics/webots/releases
  echo and start this file again.
  pause
  exit /b 1
)
start "" "%WEBOTS%" "%HERE%worlds\ned2.wbt"
