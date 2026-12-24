@echo off
setlocal
cd /d "%~dp0" || exit /b 1
echo Starting Analog Lab...
docker compose version >nul 2>&1
if errorlevel 1 (
    echo Install Docker Desktop with Compose v2 first. See https://docs.docker.com/desktop/
    goto failed
)
call local-docker.bat
if errorlevel 1 goto failed
docker info >nul 2>&1
if errorlevel 1 (
    echo Waiting for Docker Desktop...
    if exist "%ProgramFiles%\Docker\Docker\Docker Desktop.exe" (
        start "" "%ProgramFiles%\Docker\Docker\Docker Desktop.exe"
    ) else (
        docker desktop start --detach
    )
)
for /l %%i in (1,1,60) do (
    docker info >nul 2>&1 && goto ready
    timeout /t 2 /nobreak >nul
)
echo Docker is unavailable. Start Docker Desktop in Linux container mode and retry.
goto failed

:ready
if not exist results mkdir results
set "labId="
for /f %%i in ('docker ps -q --filter "name=^/tinkerglass-analog-session$" --filter "label=org.tinkerglass.analog.launcher=1"') do set "labId=%%i"
if defined labId goto waitlab
echo Preparing receivers. The first build downloads dependencies.
docker compose -f compose.yaml build lab
if errorlevel 1 goto failed
docker compose -f compose.yaml run --rm --detach --service-ports --name tinkerglass-analog-session --label org.tinkerglass.analog.launcher=1 -e LAB_AUTOSTOP=1 lab
if errorlevel 1 goto failed
set "labId=tinkerglass-analog-session"

:waitlab
for /l %%i in (1,1,45) do (
    for /f %%h in ('docker inspect --format "{{.State.Health.Status}}" "%labId%"') do if "%%h"=="healthy" goto openlab
    docker inspect "%labId%" >nul 2>&1 || goto failed
    powershell.exe -NoProfile -Command "Start-Sleep -Seconds 2"
)
docker logs --tail 15 "%labId%"
docker stop "%labId%"
goto failed

:openlab
set "labPort="
for /f "tokens=2 delims=:" %%p in ('docker port "%labId%" 8765/tcp') do set "labPort=%%p"
if not defined labPort goto failed
set "labUrl=http://127.0.0.1:%labPort%"
echo Opening %labUrl%
start "" "%labUrl%"
exit /b 0

:failed
echo Analog Lab could not start. See the message above.
pause
exit /b 1
