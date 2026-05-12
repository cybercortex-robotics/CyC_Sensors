#!/usr/bin/env bash
set -Eeuo pipefail

sudo apt update

# Tools for development
sudo apt install -y --no-install-recommends \
    pkg-config \
    lldb \
    ninja-build \
    ccache \
    clangd \
    iwyu \
    clang-format

# Dependencies for CyC_Comm
sudo apt install -y --no-install-recommends \
    qtbase5-dev qtbase5-dev-tools \
    libeigen3-dev \
    libconfig++-dev \
    libmsgpack-cxx-dev \
    libmsgpack-dev \
    liboctomap-dev \
    liboctovis-dev \
    libopencv-dev libopencv-contrib-dev \
    libzstd-dev \
    libcurlpp-dev \
    nlohmann-json3-dev \
    libspdlog-dev \
    libenet-dev \
    libzip-dev \
    libusb-1.0-0-dev \
    apt-transport-https

# Ensure the directory exists
sudo mkdir -p /etc/apt/keyrings

# Download and dearmor
curl -sSf https://librealsense.realsenseai.com/Debian/librealsenseai.asc | \
gpg --dearmor | sudo tee /etc/apt/keyrings/librealsenseai.gpg > /dev/null

echo "deb [signed-by=/etc/apt/keyrings/librealsenseai.gpg] https://librealsense.realsenseai.com/Debian/apt-repo `lsb_release -cs` main" | \
sudo tee /etc/apt/sources.list.d/librealsense.list
sudo apt-get update
sudo apt-get install -y librealsense2-dev

# Debugging symbols
sudo apt install -y --no-install-recommends \
    ubuntu-dbgsym-keyring \
    elfutils

echo 'export DEBUGINFOD_URLS="https://debuginfod.ubuntu.com"' >> ~/.bashrc
