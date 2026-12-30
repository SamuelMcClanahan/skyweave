#!/usr/bin/env bash
# ArduCopter flies the closed-loop scenario on the PhysX plant.
#   loop.sh VEHICLE OUT_DIR [more arguments of `loop`]
# Needs setup-host.sh and setup-sitl.sh. No other Isaac Sim may run (SIM-F42).
# With --pictures rendered, --scene PLACE/LIGHT selects the bridge's scene.
# For other custom bridge settings, start serve separately.
set -euo pipefail

vehicle=$1
out=$(realpath -m -- "$2")
shift 2
here=$(cd "$(dirname "$0")" && pwd)
log=$(mktemp)
trap 'docker stop isaac >/dev/null 2>&1 || true' EXIT

args=("$@")
loop_args=()
pictures=
scene=field/overcast
instance=0
for ((i = 0; i < $#; i++)); do
  case "${args[i]}" in
    --pictures) pictures=${args[i+1]:-};;
    --pictures=*) pictures=${args[i]#*=};;
    --scene) scene=${args[i+1]:-}; i=$((i + 1)); continue;;
    --scene=*) scene=${args[i]#*=}; continue;;
    --instance) instance=${args[i+1]:-};;
    --instance=*) instance=${args[i]#*=};;
  esac
  loop_args+=("${args[i]}")
done
bridge_args=()
if [[ "$pictures" == rendered ]]; then
  bridge_args=(--pictures --scene "$scene" --instance "$instance")
  set -- "${loop_args[@]}"
fi

"$here/run.sh" -m skyweave2.drone.fullsim serve --plant isaac --seed 1 \
  --vehicle "$vehicle" ${bridge_args[@]+"${bridge_args[@]}"} >"$log" 2>&1 &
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
