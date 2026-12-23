#!/usr/bin/env bash
# One-time host setup for Ubuntu 24.04: installs Docker + NVIDIA Container Toolkit
# Run manually with sudo privileges:
#   sudo bash docker/foxy/setup_host.sh
set -euo pipefail

if [ "$EUID" -ne 0 ]; then
  echo "Please run with sudo: sudo bash $0"
  exit 1
fi

echo "[1/4] Installing docker.io + curl + gpg..."
# Use only main Ubuntu sources so an unrelated broken third-party repo
# (e.g. cyberbotics.com 404) cannot abort apt-get update.
apt-get update -o Dir::Etc::sourceparts="-" -o APT::Get::List-Cleanup="0" || true
apt-get install -y docker.io curl gnupg

echo "[2/4] Adding NVIDIA Container Toolkit repository..."
install -m 0755 -d /usr/share/keyrings
curl -fsSL https://nvidia.github.io/libnvidia-container/gpgkey \
  | gpg --dearmor --yes -o /usr/share/keyrings/nvidia-container-toolkit-keyring.gpg
curl -s -L https://nvidia.github.io/libnvidia-container/stable/deb/nvidia-container-toolkit.list \
  | sed 's#deb https://#deb [signed-by=/usr/share/keyrings/nvidia-container-toolkit-keyring.gpg] https://#g' \
  > /etc/apt/sources.list.d/nvidia-container-toolkit.list

echo "[3/4] Installing nvidia-container-toolkit..."
apt-get update \
  -o Dir::Etc::sourcelist="/etc/apt/sources.list.d/nvidia-container-toolkit.list" \
  -o Dir::Etc::sourceparts="-" \
  -o APT::Get::List-Cleanup="0"
apt-get install -y nvidia-container-toolkit
nvidia-ctk runtime configure --runtime=docker

echo "[4/4] Restarting docker & adding ${SUDO_USER:-$USER} to docker group..."
systemctl enable docker
systemctl restart docker
if [ -n "${SUDO_USER:-}" ]; then
  usermod -aG docker "$SUDO_USER"
fi

echo "=== Host setup complete! ==="
echo "Run without needing to log out:"
echo "  sg docker -c 'bash docker/foxy/build.sh && bash docker/foxy/run.sh bash docker/foxy/build_workspaces.sh'"
