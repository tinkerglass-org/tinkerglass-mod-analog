# Sourced by both launchers. Never send a build or stop request to a remote daemon.
endpoint=$(docker context inspect --format '{{.Endpoints.docker.Host}}')
if [ -z "${DOCKER_CONTEXT:-}" ] && [ -n "${DOCKER_HOST:-}" ]; then endpoint=$DOCKER_HOST; fi
case "$endpoint" in
    unix://*) ;;
    *) echo "Select a local Docker context and clear DOCKER_HOST before using Analog Lab." >&2; exit 1 ;;
esac
lab_id() {
    docker ps -q --filter 'name=^/tinkerglass-analog-session$' --filter label=org.tinkerglass.analog.launcher=1
}
