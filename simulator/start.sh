#!/bin/sh
set -eu
cd "$(dirname "$0")"
platform=$(uname -s)
if [ "$platform" = Darwin ]; then
    PATH="/usr/local/bin:/opt/homebrew/bin:$HOME/.docker/bin:$PATH"
fi
if ! docker compose version >/dev/null 2>&1; then
    echo "Install Docker with Compose v2 first. See https://docs.docker.com/compose/install/" >&2
    exit 1
fi
. ./local-docker.sh
if ! docker info >/dev/null 2>&1; then
    echo "Waiting for Docker..."
    if [ "$platform" = Darwin ]; then
        open -a Docker
    elif ! docker desktop start --detach; then
        echo "Start Docker Engine or Docker Desktop and retry." >&2
        exit 1
    fi
    tries=60
    until docker info >/dev/null 2>&1; do
        tries=$((tries - 1))
        if [ "$tries" -eq 0 ]; then
            echo "Docker did not become ready. Check its startup messages." >&2
            exit 1
        fi
        sleep 2
    done
fi

mkdir -p results
if [ "$platform" = Linux ]; then
    # The results bind mount belongs to the host user, mapped to 0:0 by rootless Docker.
    security=$(docker info --format '{{json .SecurityOptions}}')
    case "$security" in
        *'"name=rootless"'*) LAB_USER=0:0 ;;
        *) LAB_USER="$(id -u):$(id -g)" ;;
    esac
    export LAB_USER
fi
id=$(lab_id)
if [ -z "$id" ]; then
    echo "Preparing receivers. The first build downloads dependencies."
    docker compose -f compose.yaml build lab
    id=$(docker compose -f compose.yaml run --rm --detach --service-ports --name tinkerglass-analog-session \
        --label org.tinkerglass.analog.launcher=1 -e LAB_AUTOSTOP=1 lab)
fi
tries=45
until [ "$(docker inspect --format '{{.State.Health.Status}}' "$id")" = healthy ]; do
    tries=$((tries - 1))
    if [ "$tries" -eq 0 ] || ! docker inspect "$id" >/dev/null 2>&1; then
        echo "Analog Lab failed to start. Check Docker and results folder permissions." >&2
        docker logs --tail 15 "$id" || true
        docker stop "$id" || true
        exit 1
    fi
    sleep 2
done
address=$(docker port "$id" 8765/tcp)
echo "Analog Lab is ready at http://$address"
if [ "$platform" = Darwin ]; then
    open "http://$address"
elif command -v xdg-open >/dev/null && [ -n "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]; then
    xdg-open "http://$address"
fi
