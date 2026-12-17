#!/usr/bin/env bash
set -e

CONTAINER_NAME="robotics_lab_container"

if ! docker ps --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
    echo "Container '${CONTAINER_NAME}' is not running. Start it first with ./docker_run_container.sh"
    exit 1
fi

docker exec -it "${CONTAINER_NAME}" bash
