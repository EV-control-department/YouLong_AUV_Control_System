#!/usr/bin/env bash
# Builds the youlong-auv:foxy image (staging a lightweight copy of Stonefish source).
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
STONEFISH_SRC="${STONEFISH_SRC:-/home/origin/stonefish}"
IMAGE_TAG="${IMAGE_TAG:-youlong-auv:foxy}"

if [ ! -f "$STONEFISH_SRC/CMakeLists.txt" ]; then
  echo "ERROR: Stonefish source not found at $STONEFISH_SRC"
  echo "Set STONEFISH_SRC=/path/to/stonefish and re-run."
  exit 1
fi

CTX_DIR="$(mktemp -d /tmp/youlong_foxy_ctx.XXXXXX)"
trap 'rm -rf "$CTX_DIR"' EXIT

echo "[1/2] Staging minimal Docker build context (excluding stonefish/build, .git, docs)..."
cp "$SCRIPT_DIR/Dockerfile" "$SCRIPT_DIR/entrypoint.sh" "$CTX_DIR/"
mkdir -p "$CTX_DIR/stonefish"
tar -C "$STONEFISH_SRC" \
    --exclude='./build' \
    --exclude='./.git' \
    --exclude='./docs' \
    --exclude='./Tests' \
    -cf - . | tar -C "$CTX_DIR/stonefish" -xf -

echo "[2/2] Building image $IMAGE_TAG ..."
docker build \
    --network=host \
    --build-arg USER_UID="$(id -u)" \
    --build-arg USER_GID="$(id -g)" \
    -t "$IMAGE_TAG" \
    "$CTX_DIR"

echo "=== Built $IMAGE_TAG successfully! ==="
echo "Next step:"
echo "  bash docker/foxy/run.sh bash docker/foxy/build_workspaces.sh"
