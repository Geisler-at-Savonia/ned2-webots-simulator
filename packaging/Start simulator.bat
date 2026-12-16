@echo off
rem Starts the simulated Ned2 with the Python in this folder (it has PyNiryo).
rem Webots runs without its window, and the control panel opens in the browser. Closing that tab ends Webots.
rem Words after it:  --window  with Webots' own window;  ned2_conveyor.wbt  another world from the folder worlds;
rem                  --find-webots  only says where Webots is.
setlocal
set "HERE=%~dp0"
set "PATH=%HERE%python;%HERE%python\Scripts;%PATH%"
set "PYTHONDONTWRITEBYTECODE=1"

rem Where is Webots? First the version this simulator was made for, then any. Its setup notes the folder in the registry.
rem R2027a keeps its program in msys64\ucrt64\bin, older versions in msys64\mingw64\bin.
set "NEEDED=R2027a"
set "WEBOTS="
set "USERS="
set "EVERYBODYS="
set "KEY=Software\Microsoft\Windows\CurrentVersion\Uninstall\Webots_is1"
for /f "tokens=2,*" %%A in ('reg query "HKCU\%KEY%" /v InstallLocation 2^>nul ^| find "REG_SZ"') do set "USERS=%%B"
for /f "tokens=2,*" %%A in ('reg query "HKLM\%KEY%" /v InstallLocation /reg:64 2^>nul ^| find "REG_SZ"') do set "EVERYBODYS=%%B"
for %%V in ("%NEEDED%" "R") do for %%R in ("%USERS%" "%EVERYBODYS%" "%WEBOTS_HOME%" "%LOCALAPPDATA%\Programs\Webots" "%ProgramFiles%\Webots") do for %%B in (ucrt64 mingw64) do call :look "%%~V" "%%~R" %%B
if /i "%~1"=="--find-webots" (
  if not defined WEBOTS exit /b 1
  echo "%WEBOTS%"
  exit /b 0
)
if not defined WEBOTS (
  echo Webots was not found on this computer. Run the simulator's setup again, or install Webots %NEEDED% from
  echo https://github.com/cyberbotics/webots/releases/tag/%NEEDED%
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
for /l %%N in (1,1,120) do (
  curl.exe --silent --fail --max-time 3 --output nul "%PAGE%" && exit /b 0
  ping -n 2 127.0.0.1 >nul
)
echo The simulator has not answered for two minutes. Webots was found here, and it should be version %NEEDED%:
echo "%WEBOTS%"
pause
exit /b 1

:look
rem %1 a version or the beginning of one, %2 a folder, %3 the place of the program in it
if defined WEBOTS exit /b
if "%~2"=="" exit /b
set "FOLDER=%~2"
if "%FOLDER:~-1%"=="\" set "FOLDER=%FOLDER:~0,-1%"
if not exist "%FOLDER%\msys64\%3\bin\webotsw.exe" exit /b
findstr /b /c:"%~1" "%FOLDER%\resources\version.txt" >nul 2>nul && set "WEBOTS=%FOLDER%\msys64\%3\bin\webotsw.exe"
exit /b
