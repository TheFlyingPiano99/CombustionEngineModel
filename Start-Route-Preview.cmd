@echo off
setlocal
set "simulator=%~dp0build\route-verify\Release\CombustionEngineModel-8.7.3.exe"
if not exist "%simulator%" (
    echo Route preview missing at "%simulator%".
    pause
    exit /b 1
)
start "Route preview" /D "%~dp0build\route-verify\Release" "%simulator%"
