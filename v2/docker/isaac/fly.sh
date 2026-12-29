#!/usr/bin/env bash
# Step 3: ArduCopter flies the scripted check on the PhysX plant.
#   fly.sh VEHICLE REPORT.json [more arguments of `check`]
# Needs setup-host.sh and setup-sitl.sh. No other Isaac Sim may run (SIM-F42).
set -euo pipefail

vehicle=$1
report=$(realpath -m -- "$2")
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
.venv/bin/python -m skyweave2.drone.fullsim check --external --seed 1 --speedup 1 \
  --vehicle "$vehicle" "$@" >"$report" || status=$?
echo "check ended with status $status; report: $report"
exit "$status"
