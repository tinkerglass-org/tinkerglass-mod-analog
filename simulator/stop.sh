#!/bin/sh
set -eu
cd "$(dirname "$0")"
PATH="/usr/local/bin:/opt/homebrew/bin:$HOME/.docker/bin:$PATH"
. ./local-docker.sh
id=$(lab_id)
if [ -z "$id" ]; then
    echo "Analog Lab is already stopped."
    exit 0
fi
docker exec "$id" python3 simulator/lab/stop.py || docker stop "$id"
