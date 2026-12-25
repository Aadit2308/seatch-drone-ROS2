#!/bin/bash
# Installs ROS 2 Jazzy, Gazebo Harmonic and all build tools into ~/.sar_ros. Works on Ubuntu 24.04 and 26.04.
# These are the exact package versions the project was tested with. Nothing in your system ROS is changed.
# Safe to run again: finished downloads are kept. To uninstall: rm -rf ~/.sar_ros
set -eo pipefail
cd "$(dirname "$0")"
SAR_ROS="${SAR_ROS:-$HOME/.sar_ros}"
step() { echo -e "\n\033[1;32m== $* ==\033[0m"; }

[ "$(uname -m)" = "x86_64" ] || { echo "This needs a 64-bit Intel or AMD computer. You have $(uname -m)."; exit 1; }
[ "$EUID" -ne 0 ] || [ -n "$SAR_ALLOW_ROOT" ] || { echo "Run it as your normal user, without sudo."; exit 1; }
if [ -f "$SAR_ROS/ready" ]; then echo "Already installed. Next: bash scripts/2_build.sh"; exit 0; fi
free_gb=$(df --output=avail -BG "$HOME" | tail -1 | tr -dc 0-9)
[ "$free_gb" -ge 15 ] || { echo "Only ${free_gb} GB free. At least 15 GB is needed."; exit 1; }

step "1/3 Small system tools"
need=""
for c in curl bzip2; do command -v $c >/dev/null || need="$need $c"; done
if command -v dpkg >/dev/null; then for p in libgl1 libegl1 libopengl0; do dpkg -s $p >/dev/null 2>&1 || need="$need $p"; done; fi
if [ -n "$need" ]; then sudo apt-get update && sudo apt-get install -y $need; else echo "Already there"; fi

step "2/3 Package installer"
mkdir -p "$SAR_ROS"
if [ ! -x "$SAR_ROS/bin/micromamba" ]; then
  curl -fL --retry 5 -o "$SAR_ROS/mm.tar.bz2" https://conda.anaconda.org/conda-forge/linux-64/micromamba-2.0.5-0.tar.bz2
  tar -xjf "$SAR_ROS/mm.tar.bz2" -C "$SAR_ROS" bin/micromamba && rm "$SAR_ROS/mm.tar.bz2"
fi

step "3/3 ROS 2 Jazzy and Gazebo Harmonic (big download, please wait)"
export MAMBA_ROOT_PREFIX="$SAR_ROS"
rm -rf "$SAR_ROS/envs/ros"
"$SAR_ROS/bin/micromamba" create -y -n ros --file ros_environment.lock || {
  echo -e "\nThe download stopped. Check the internet connection and run this script again. It keeps what it already has."; exit 1; }
"$SAR_ROS/bin/micromamba" clean -y --tarballs >/dev/null 2>&1 || true
touch "$SAR_ROS/ready"
echo -e "\nInstalled. Next: bash scripts/2_build.sh"
