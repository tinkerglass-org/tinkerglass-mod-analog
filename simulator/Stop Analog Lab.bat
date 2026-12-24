@echo off
setlocal
cd /d "%~dp0" || exit /b 1
call local-docker.bat
if errorlevel 1 goto failed
docker info >nul 2>&1
if errorlevel 1 goto failed
for /f %%i in ('docker ps -q --filter "name=^/tinkerglass-analog-session$" --filter "label=org.tinkerglass.analog.launcher=1"') do (
    docker exec %%i python3 simulator/lab/stop.py || docker stop %%i
)
if not errorlevel 1 exit /b 0
:failed
echo Could not stop Analog Lab. Check Docker Desktop.
pause
exit /b 1
