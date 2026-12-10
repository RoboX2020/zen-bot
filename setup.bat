@echo off
rem ============================================================
rem  zen-bot - one-click windows setup
rem  double-click this file. it finds (or installs) python,
rem  then installs the one library the code needs on windows.
rem  safe to run again - every step skips what is already done.
rem ============================================================
setlocal
cd /d "%~dp0"
title zen-bot windows setup

echo ============================================================
echo   zen-bot - one-click windows setup
echo ============================================================
echo.

rem ---- 1. find python -------------------------------------------
set "PYCMD="
py -3 --version >nul 2>&1 && set "PYCMD=py -3"
if not defined PYCMD (
    python --version >nul 2>&1 && set "PYCMD=python"
)

if not defined PYCMD goto :install_python
goto :have_python

:install_python
echo python was not found on this pc. trying to install python 3.12
echo with winget, the built-in windows package manager...
echo.
winget --version >nul 2>&1
if errorlevel 1 (
    echo winget is not available on this pc, so python cannot be
    echo installed automatically. do this instead:
    echo   1. download python 3.12 from https://www.python.org/downloads/
    echo   2. run the installer, tick "Add python.exe to PATH",
    echo      and keep "tcl/tk and IDLE" ticked
    echo   3. double-click this file again
    start https://www.python.org/downloads/
    pause
    exit /b 1
)
winget install -e --id Python.Python.3.12 --accept-package-agreements --accept-source-agreements
if errorlevel 1 (
    echo.
    echo the python install did not finish. run this file again,
    echo or install python 3.12 by hand from python.org.
    pause
    exit /b 1
)
echo.
echo python was just installed. close this window and double-click
echo setup.bat again so windows picks it up.
pause
exit /b 0

:have_python
echo using python: %PYCMD%
%PYCMD% --version
echo.

rem ---- 2. install the one library windows needs -----------------
echo installing windows-curses, the only package the code needs
echo on windows...
%PYCMD% -m pip install --upgrade pip >nul 2>&1
%PYCMD% -m pip install --upgrade windows-curses
if errorlevel 1 (
    echo.
    echo ERROR: pip could not install windows-curses.
    echo check the internet connection and run this file again.
    pause
    exit /b 1
)
echo.

rem ---- 3. check tkinter (optional, only for the wasd gui) -------
%PYCMD% -c "import tkinter" >nul 2>&1
if errorlevel 1 (
    echo note: tkinter is missing, so the ur5e_wasd gui window will
    echo not open. the terminal version still works:
    echo   %PYCMD% ur5e_wasd.py --cli
    echo to get the gui later: re-run the python installer, choose
    echo Modify, and tick "tcl/tk and IDLE".
    echo.
)

rem ---- 4. sanity-check the code ---------------------------------
%PYCMD% -c "import curses, sand_patterns, cursive_font; print('code check passed')"
if errorlevel 1 (
    echo.
    echo ERROR: the code check failed. run this file again,
    echo or re-download the repo.
    pause
    exit /b 1
)
echo.

echo ============================================================
echo   setup complete.
echo.
echo   try it without a robot:    %PYCMD% sand_art.py --dry-run
echo   with the robot plugged in: %PYCMD% sand_art.py
echo.
echo   the first time it runs, windows firewall will ask about
echo   python - click "Allow access" (private networks is enough).
echo   full steps: README.md, "windows quickstart"
echo ============================================================
pause
