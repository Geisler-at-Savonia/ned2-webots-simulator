@echo off
rem Opens a command window in which "python" is the Python of this download (it has PyNiryo).
rem Example:  python examples\first_program.py
for %%F in ("%~dp0..") do set "HERE=%%~fF"
set "PATH=%HERE%\python;%HERE%\python\Scripts;%PATH%"
cd /d "%HERE%"
cmd /k echo Type for example:  python examples\first_program.py
