#!/usr/bin/env bash
set -euo pipefail

# With no arguments, check the step 0 imports. Otherwise pass arguments to
# Isaac Sim's python.sh. Run on the licensed VM (SIM-D19).
src=$(cd "$(dirname "$0")/../../src" && pwd)
if (($# == 0)); then
  set -- -c 'import sys, numpy, yaml; print("Python", sys.version.split()[0], "numpy", numpy.__version__, "PyYAML", yaml.__version__)'
fi

isaac_dir="$HOME/docker/isaac-sim"
out_dir="$HOME/sim-out"
dirs=(
  "$isaac_dir/cache/main"
  "$isaac_dir/cache/computecache"
  "$isaac_dir/cache/kit"
  "$isaac_dir/kit-data"
  "$isaac_dir/logs"
  "$isaac_dir/config"
  "$isaac_dir/data"
  "$isaac_dir/pkg"
  "$out_dir"
)

mkdir -p -- "${dirs[@]}"
for dir in "${dirs[@]}"; do
  if [[ "$(stat -c '%u:%g' -- "$dir")" != 1234:1234 ]]; then
    sudo chown 1234:1234 -- "$dir"
  fi
done

# NVIDIA's models from fetch-assets.sh, when they are there: --assets /work/assets
assets=()
if [[ -d "$HOME/nvidia-assets" ]]; then
  assets=(-v "$HOME/nvidia-assets:/work/assets:ro")
fi

exec docker run --runtime=nvidia --name isaac --rm --gpus all --network host -u 1234:1234 \
  --entrypoint /isaac-sim/python.sh -w /isaac-sim -e ACCEPT_EULA=Y \
  -e NVIDIA_DRIVER_CAPABILITIES=all -e PYTHONPATH=/work/src \
  -v "$isaac_dir/cache/main:/isaac-sim/.cache" \
  -v "$isaac_dir/cache/kit:/isaac-sim/kit/cache" \
  -v "$isaac_dir/cache/computecache:/isaac-sim/.nv/ComputeCache" \
  -v "$isaac_dir/kit-data:/isaac-sim/kit/data" \
  -v "$isaac_dir/logs:/isaac-sim/.nvidia-omniverse/logs" \
  -v "$isaac_dir/config:/isaac-sim/.nvidia-omniverse/config" \
  -v "$isaac_dir/data:/isaac-sim/.local/share/ov/data" \
  -v "$isaac_dir/pkg:/isaac-sim/.local/share/ov/pkg" \
  -v "$src:/work/src:ro" "${assets[@]}" \
  -v "$out_dir:/work/out" \
  nvcr.io/nvidia/isaac-sim:6.3.0 "$@"
