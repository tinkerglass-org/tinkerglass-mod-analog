@echo off
setlocal
set "endpoint="
for /f "delims=" %%h in ('docker context inspect --format "{{.Endpoints.docker.Host}}"') do set "endpoint=%%h"
if not defined DOCKER_CONTEXT if defined DOCKER_HOST set "endpoint=%DOCKER_HOST%"
if /i "%endpoint:~0,17%"=="npipe:////./pipe/" exit /b 0
echo Select a local Docker Desktop context and clear DOCKER_HOST before using Analog Lab.
exit /b 1
