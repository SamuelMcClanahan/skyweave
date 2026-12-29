#!/usr/bin/env bash
# Reproduce step 0 on a fresh Brev L40S VM with the NVIDIA CUDA apt source,
# Docker and NVIDIA Container Toolkit already installed. Run on an idle VM.
set -euo pipefail

sudo apt-get update -qq
sudo apt-get install -y vulkan-tools
driver=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader)
if [[ $driver == 565.57.01 ]]; then
  # The stock Ubuntu 22.04.5 image holds its 565 packages. Replace them
  # in one transaction, keeping the separate container toolkit installed.
  sudo apt-get install -y nvidia-driver-pinning-595.58.03
  mapfile -t old < <(dpkg-query -W -f='${db:Status-Status} ${Package}\n' | awk '$1=="installed" && $2~/^(cuda-drivers|nvidia-|libnvidia-|xserver-xorg-video-nvidia).*-565$/ {print $2 "-"}')
  packages=(nvidia-open nvidia-modprobe nvidia-settings nvidia-prime- "${old[@]}")
  sudo env DEBIAN_FRONTEND=noninteractive NEEDRESTART_MODE=l apt-get install -y --allow-change-held-packages "${packages[@]}"
  # Load the new kernel modules on this idle image without a VM reboot.
  # Rebuild GDRCopy against the new driver's exported symbols.
  test "$(modinfo -F version nvidia)" = 595.58.03
  sudo systemctl stop nvidia-dcgm nvidia-persistenced
  trap 'sudo systemctl start nvidia-persistenced nvidia-dcgm' EXIT
  sudo modprobe -r gdrdrv nvidia_drm nvidia_modeset nvidia_uvm nvidia
  sudo modprobe nvidia
  sudo modprobe nvidia_uvm
  sudo modprobe nvidia_drm
  sudo systemctl start nvidia-persistenced nvidia-dcgm
  trap - EXIT
  sudo dkms build --force -m gdrdrv -v 2.4.1 -k "$(uname -r)"
  sudo dkms install --force -m gdrdrv -v 2.4.1 -k "$(uname -r)"
  sudo modprobe gdrdrv
  driver=$(nvidia-smi --query-gpu=driver_version --format=csv,noheader)
fi

if ! dpkg --compare-versions "$driver" ge 595.58.03; then
  echo "Review driver $driver before running Isaac Sim." >&2
  exit 1
fi

here=$(cd "$(dirname "$0")" && pwd)
VK_ICD_FILENAMES=/usr/share/vulkan/icd.d/nvidia_icd.json "$here/preflight.sh"
docker run --rm --runtime=nvidia --gpus all nvcr.io/nvidia/cuda:12.8.0-base-ubuntu24.04 nvidia-smi
docker pull nvcr.io/nvidia/isaac-sim:6.3.0
"$here/run.sh"
