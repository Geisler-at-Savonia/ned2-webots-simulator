@echo off
rem Starts the simulated Ned2 with the Python in this folder (it has PyNiryo).
rem Webots runs without its window, and the control panel opens in the browser. Closing that tab ends Webots.
rem Words after it:  --window  with Webots' own window;  ned2_conveyor.wbt  another world from the folder worlds.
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

set "WORLD=ned2.wbt"
set "WINDOW="
for %%W in (%*) do if "%%~W"=="--window" (set "WINDOW=1") else set "WORLD=%%~W"
if defined WINDOW (
  start "" "%WEBOTS%" "%HERE%worlds\%WORLD%"
  exit /b 0
)
set "PAGE=http://localhost:1234/robot_windows/ned2_panel/ned2_panel.html?name=Ned2"
rem The browser was ended without closing the tab, and the simulator still runs: open the page again.
curl.exe --silent --fail --max-time 3 --output nul "%PAGE%" && (
  echo The simulator is already running. Its control panel opens in your browser.
  start "" "%PAGE%"
  exit /b 0
)
echo The simulator is starting. The control panel opens in your browser in a few seconds.
echo This window closes by itself.
set "NED2_BROWSER=1"
start "" "%WEBOTS%" --batch --minimize --no-rendering "%HERE%worlds\%WORLD%"
for /l %%N in (1,1,60) do (
  curl.exe --silent --fail --max-time 3 --output nul "%PAGE%" && exit /b 0
  ping -n 2 127.0.0.1 >nul
)
echo The simulator has not answered for a minute. Is Webots R2027a installed?
pause
exit /b 1
