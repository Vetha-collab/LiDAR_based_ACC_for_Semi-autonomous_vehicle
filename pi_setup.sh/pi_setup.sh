#!/bin/bash
# ============================================================
# Raspberry Pi 5 - Ubuntu Basic Setup Script
# ============================================================

# 1. Update package lists and upgrade installed packages
sudo apt update && sudo apt upgrade -y

# 2. Install basic utilities
sudo apt install -y curl wget git unzip zip tar htop nano vim software-properties-common

# 3. Install build essentials (compilation tools)
sudo apt install -y build-essential cmake make gcc g++ pkg-config

# 4. Install Python development tools
sudo apt install -y python3 python3-pip python3-dev python3-venv python3-colcon-common-extensions

# 5. Install libraries commonly needed for robotics / ROS / OpenCV
sudo apt install -y libssl-dev libffi-dev libxml2-dev libxslt1-dev libjpeg-dev zlib1g-dev

# 6. Networking & system monitoring tools
sudo apt install -y net-tools iputils-ping traceroute

# 7. Optional: Install OpenSSH server (if you want to SSH into the Pi)
sudo apt install -y openssh-server

# 8. Clean up
sudo apt autoremove -y
sudo apt clean

echo "============================================================"
echo "✅ Raspberry Pi 5 Basic System Setup Completed!"
echo "Reboot recommended: sudo reboot"
echo "============================================================"

