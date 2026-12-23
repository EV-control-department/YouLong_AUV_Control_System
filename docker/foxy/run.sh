#!/usr/bin/env bash
# Launches an interactive or command session inside the youlong-auv:foxy container
# with full NVIDIA GPU + X11 GUI + host networking (native Foxy <-> Foxy DDS!).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/../.." && pwd)"
IMAGE_TAG="${IMAGE_TAG:-youlong-auv:foxy}"
CONTAINER_NAME="${CONTAINER_NAME:-youlong-foxy}"

# Allow local Docker X11 access for Stonefish rendering window
if [ -n "${DISPLAY:-}" ] && command -v xhost >/dev/null 2>&1; then
  xhost +local:docker >/dev/null 2>&1 || true
fi

DOCKER_ARGS=(
  --rm
  --name "$CONTAINER_NAME"
  --gpus all
  --net=host
  --ipc=host
  --shm-size=4g
  --user "$(id -u):$(id -g)"
  -e "DISPLAY=${DISPLAY:-:0}"
  -e "QT_X11_NO_MITSHM=1"
  -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}"
  -e "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  -e "NVIDIA_VISIBLE_DEVICES=all"
  -e "NVIDIA_DRIVER_CAPABILITIES=all"
  -e "__NV_PRIME_RENDER_OFFLOAD=1"
  -e "__GLX_VENDOR_LIBRARY_NAME=nvidia"
  -e "HOME=/tmp/auv_home"
  -v /tmp/.X11-unix:/tmp/.X11-unix:rw
  -v "$REPO_ROOT:/ws:rw"
)

if [ -t 0 ] && [ -t 1 ]; then
  DOCKER_ARGS=(-it "${DOCKER_ARGS[@]}")
else
  DOCKER_ARGS=(-i "${DOCKER_ARGS[@]}")
fi

if [ -n "${XAUTHORITY:-}" ] && [ -f "$XAUTHORITY" ]; then
  DOCKER_ARGS+=(-e "XAUTHORITY=$XAUTHORITY" -v "$XAUTHORITY:$XAUTHORITY:ro")
fi

# Add GPU / DRI device nodes if present
for dev in /dev/dri /dev/nvidia0 /dev/nvidiactl /dev/nvidia-modeset; do
  if [ -e "$dev" ]; then
    DOCKER_ARGS+=(--device "$dev:$dev")
  fi
done

if [ "$#" -eq 0 ]; then
  exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_TAG" bash
else
  exec docker run "${DOCKER_ARGS[@]}" "$IMAGE_TAG" "$@"
fi
