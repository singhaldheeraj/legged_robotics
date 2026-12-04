@echo off
REM Double-click this file to start the Servo Controller GUI
cd /d "%~dp0"

set PYTHON=python
where %PYTHON% >nul 2>nul
if errorlevel 1 set PYTHON=py
where %PYTHON% >nul 2>nul
if errorlevel 1 (
    echo Python was not found. Please install Python from https://www.python.org
    pause
    exit /b 1
)

%PYTHON% -c "import serial" >nul 2>nul
if errorlevel 1 (
    echo Installing pyserial...
    %PYTHON% -m pip install -r requirements.txt
)

%PYTHON% servo_gui.py
if errorlevel 1 pause
