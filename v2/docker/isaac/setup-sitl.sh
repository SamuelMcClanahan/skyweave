#!/usr/bin/env bash
# This repo's Python 3.10 environment and the pinned ArduCopter SITL on the GPU host,
# for step 3 (SIM-F45). Run from the checkout, after setup-host.sh.
set -euo pipefail

cd "$(dirname "$0")/../.."
if [[ ! -x "$HOME/.local/bin/uv" ]]; then
  curl -LsSf https://astral.sh/uv/install.sh | env UV_NO_MODIFY_PATH=1 sh
fi
"$HOME/.local/bin/uv" sync --extra dev
.venv/bin/python -c "from skyweave2.drone.sitl import ensure_sitl; print(ensure_sitl())"
