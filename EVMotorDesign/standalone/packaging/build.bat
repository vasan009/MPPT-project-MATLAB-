@echo off
REM Build the standalone EVMotorDesign.exe on Windows.
REM
REM   cd EVMotorDesign\standalone
REM   packaging\build.bat
REM
REM The result is dist\EVMotorDesign.exe, which runs with no Python,
REM no MATLAB and no MATLAB Runtime.
setlocal
cd /d "%~dp0.."

if "%PYTHON%"=="" set PYTHON=python

echo ==^> Installing build dependencies
%PYTHON% -m pip install --upgrade pip || goto :fail
%PYTHON% -m pip install -r requirements.txt pyinstaller || goto :fail

echo ==^> Running the test suite
%PYTHON% -m unittest discover -s tests -t . || goto :fail

echo ==^> Building the executable
%PYTHON% -m PyInstaller packaging\EVMotorDesign.spec --noconfirm --clean || goto :fail

echo ==^> Smoke-testing the executable
dist\EVMotorDesign.exe --version || goto :fail
dist\EVMotorDesign.exe --no-gui -p escooter || goto :fail

echo.
echo Built: %CD%\dist\EVMotorDesign.exe
exit /b 0

:fail
echo.
echo BUILD FAILED with error %errorlevel%
exit /b %errorlevel%
