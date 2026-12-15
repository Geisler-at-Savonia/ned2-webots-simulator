@echo off
rem Opens a command window in which "python" is the Python of this folder (it has PyNiryo).
rem Example:  python examples\first_program.py
set "PATH=%~dp0python;%~dp0python\Scripts;%PATH%"
cd /d "%~dp0"
cmd /k echo Type for example:  python examples\first_program.py
