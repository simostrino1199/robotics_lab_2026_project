#!/usr/bin/env bash
set -e

IMAGE_NAME="${1:-robotics_lab_2026}"
CONTAINER_NAME="robotics_lab_container"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PARENT_DIR="$(dirname "${SCRIPT_DIR}")"
if [ -d "${PARENT_DIR}/src" ]; then
    WS_DIR="${PARENT_DIR}"
else
    WS_DIR="${PARENT_DIR}/ros2_ws"
fi

mkdir -p "${WS_DIR}/src"

if [ -n "${DISPLAY}" ]; then
    xhost +local:docker >/dev/null 2>&1 || true
fi

# Remove previous exited container with the same name if present
if docker ps -a --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
    if docker ps --format '{{.Names}}' | grep -qx "${CONTAINER_NAME}"; then
        echo "Container '${CONTAINER_NAME}' is already running. Attaching..."
        docker exec -it "${CONTAINER_NAME}" bash
        exit 0
    else
        docker rm "${CONTAINER_NAME}" >/dev/null
    fi
fi

DRI_ARGS=""
if [ -d /dev/dri ]; then
    DRI_ARGS="--device=/dev/dri:/dev/dri"
    if [ -e /dev/dri/renderD128 ]; then
        RENDER_GID=$(stat -c '%g' /dev/dri/renderD128)
        DRI_ARGS="${DRI_ARGS} --group-add ${RENDER_GID}"
    fi
    if [ -e /dev/dri/card0 ]; then
        VIDEO_GID=$(stat -c '%g' /dev/dri/card0)
        DRI_ARGS="${DRI_ARGS} --group-add ${VIDEO_GID}"
    fi
fi

docker run -it \
    --name "${CONTAINER_NAME}" \
    --net=host \
    --ipc=host \
    --privileged \
    -e DISPLAY="${DISPLAY}" \
    -e QT_X11_NO_MITSHM=1 \
    -v /tmp/.X11-unix:/tmp/.X11-unix:rw \
    -v "${WS_DIR}:/home/user/ros2_ws:rw" \
    ${DRI_ARGS} \
    "${IMAGE_NAME}" \
    bash
