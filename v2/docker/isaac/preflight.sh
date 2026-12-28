#!/usr/bin/env bash
# Run on the GPU host before pulling Isaac Sim. See fullsim/README.md, step 0.
# Review the GPU model, VRAM and driver against the README before continuing.
set -eu

platform=$(uname -sm)
echo "$platform"
status=0
if [[ "$platform" != "Linux x86_64" ]]; then
    echo "Expected Linux x86_64 for the Isaac Sim container and SITL."
    status=1
    if [[ "$platform" == Darwin* ]]; then
        system_profiler SPDisplaysDataType | grep -E 'Chipset Model|Vendor|Metal Support|VRAM|Bus:' || true
    fi
fi

echo "Isaac Sim 6.3 Linux driver requested by the handoff: 595.58.03"
if command -v nvidia-smi >/dev/null; then
    nvidia-smi --query-gpu=name,driver_version,memory.total --format=csv || status=1
else
    echo "nvidia-smi unavailable"
    status=1
fi

if ! command -v vulkaninfo >/dev/null; then
    echo "vulkaninfo unavailable"
    status=1
elif summary=$(vulkaninfo --summary); then
    # A software renderer can enumerate successfully with no NVIDIA device.
    printf '%s\n' "$summary" | grep -E 'Vulkan Instance Version|deviceName|deviceType|driverName|driverInfo' || true
    if ! grep -Eq 'deviceName[[:space:]]*=[[:space:]]*NVIDIA' <<< "$summary"; then
        echo "Vulkan did not enumerate an NVIDIA device."
        status=1
    fi
else
    echo "vulkaninfo --summary failed"
    status=1
fi
exit "$status"
