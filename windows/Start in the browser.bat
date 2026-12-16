@echo off
rem The same as Start simulator.bat, without the Webots window: the control panel with its 3D view opens in the browser.
setlocal
set "NED2_BROWSER=1"
echo The simulator is starting. The control panel opens in your browser in a few seconds.
call "%~dp0Start simulator.bat" %*
