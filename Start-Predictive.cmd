@echo off
setlocal
set "simulator=%~dp0build\stable\Release\Passing Through.exe"
if not exist "%simulator%" set "simulator=%~dp0build\Release\Passing Through.exe"
if not exist "%simulator%" (
    echo Build the Release application first.
    exit /b 1
)
start "" "%simulator%"
