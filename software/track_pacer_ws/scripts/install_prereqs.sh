#!/usr/bin/env bash
# Build + install the eProsima Micro-XRCE-DDS-Agent.
# This is the UDP bridge that exposes PX4 uORB topics as ROS 2 topics (:8888).
set -euo pipefail

if command -v MicroXRCEAgent >/dev/null 2>&1; then
  echo "MicroXRCEAgent already installed: $(command -v MicroXRCEAgent)"
  exit 0
fi

sudo apt-get update
sudo apt-get install -y cmake build-essential git

AGENT_VERSION="v2.4.2"
TMP_DIR="$(mktemp -d)"
git clone -b "${AGENT_VERSION}" https://github.com/eProsima/Micro-XRCE-DDS-Agent.git "${TMP_DIR}/agent"

cmake -S "${TMP_DIR}/agent" -B "${TMP_DIR}/agent/build" -DCMAKE_BUILD_TYPE=Release
cmake --build "${TMP_DIR}/agent/build" -j"$(nproc)"
sudo cmake --install "${TMP_DIR}/agent/build"
sudo ldconfig

rm -rf "${TMP_DIR}"
echo "Installed. Verify with:  MicroXRCEAgent udp4 -p 8888"

