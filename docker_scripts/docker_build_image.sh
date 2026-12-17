#!/usr/bin/env bash
set -e

IMAGE_NAME="${1:-robotics_lab_2026}"
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

echo "Building Docker image: ${IMAGE_NAME} ..."
docker build -t "${IMAGE_NAME}" "${SCRIPT_DIR}"
echo "Done! Image '${IMAGE_NAME}' built successfully."
