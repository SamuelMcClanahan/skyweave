#!/usr/bin/env bash
# ArduCopter flies the closed-loop scenario on the PhysX plant.
#   loop.sh VEHICLE OUT_DIR [more arguments of `loop`]
# Needs setup-host.sh and setup-sitl.sh. No other Isaac Sim may run (SIM-F42).
# Extra arguments go to the host. For custom bridge settings, start serve separately.
set -euo pipefail

vehicle=$1
out=$(realpath -m -- "$2")
shift 2
here=$(cd "$(dirname "$0")" && pwd)
log=$(mktemp)
trap 'docker stop isaac >/dev/null 2>&1 || true' EXIT

"$here/run.sh" -m skyweave2.drone.fullsim serve --plant isaac --seed 1 \
  --vehicle "$vehicle" >"$log" 2>&1 &
for _ in $(seq 1 90); do
  if grep -q '^serving' "$log"; then break; fi
  sleep 2
done
grep '^serving' "$log" || { tail -20 "$log"; exit 3; }

cd "$here/../.."
status=0
.venv/bin/python -m skyweave2.drone.fullsim loop --external --scenario S2 --seed 1 --speedup 1 \
  --vehicle "$vehicle" --out "$out" "$@" || status=$?
echo "loop ended with status $status; output: $out"
exit "$status"
