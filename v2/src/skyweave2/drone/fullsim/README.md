# fullsim: the full simulator

ArduCopter 4.7.0 SITL flies our own vehicle physics. Isaac Sim will supply
the rigid-body engine, contact and rendered camera frames. Until a GPU
machine is available, a small reference engine stands in for Isaac Sim, so
the rest of the chain runs and is tested on any Linux x86-64 machine.

Status (2026-12-18): written at Samuel's request in a Claude Code session.
It has no phase brief and no decision ID in `DRONE_CONTRACTS_D0.md` yet. The
clauses below ([X1]-[X7]) are **Provisional** until a brief ratifies them.
Nothing here changes a fenced contract clause or the E1/E2 harness.

Every vehicle number is **Provisional**. None is Measured.

## How the parts fit

```
ArduCopter 4.7.0 SITL (--model JSON)
      |  motor PWM, UDP, one packet per physics step (lock step)
      v
  bridge.SimBridge ----> forces.ForceModel      motors, battery, thrust,
      |                        |                torque, drag, wind
      |                        v  one force + one torque
      |                  a plant (rigid body)
      |                    - rigid_body.ReferencePlant   no GPU (tested here)
      |                    - isaac_plant.IsaacPlant      PhysX (SIM-F41)
      v
  JSON reply: time, gyro, acceleration, position, velocity, attitude,
              battery voltage and current, wind
```

The force model is ours and is the same for both plants. A plant only
integrates motion, gravity and contact. So the physics that matters for the
sim-to-real gap does not depend on Isaac Sim, and Isaac Sim can be checked
against the reference plant number for number.

## Clauses (Provisional)

- **[X1] Vehicle file.** `vehicles/<name>.yaml` holds every physical number
  with a label and a source. The loader refuses unknown, missing or
  wrong-shaped parameters, an unknown label, a missing source, and a
  `Measured` value without `evidence`. `sitl_params` and `fc_params` take only
  names that the pinned binary lists. `model_id()` is the SHA-256 of the
  schema, the name and the values, the `fc_params` too when there are any.
- **[X2] Force model.** `forces.py` (its module text lists the 7 steps).
  The load is about the centre of mass, body FRD, without gravity. The same
  inputs give the same outputs. Wind enters only as air-relative velocity.
- **[X3] Plant interface.** `step(force_b, torque_b, dt)` returns position,
  velocity, attitude, body rates, specific force and angular acceleration, in
  NED and FRD. The reference plant has a flat ground and no other contact.
- **[X4] JSON backend.** The wire format of ArduPilot 4.7.0
  (`json_backend.py` module text). Loopback only. A repeated frame count
  gets the last reply again and no physics step. A lower frame count resets
  the physics.
- **[X5] Frames.** ArduPilot is NED / FRD. Isaac Sim is ENU / FLU.
  `frames.py` converts vectors, quaternions, inertia and the camera mount.
- **[X6] Flight check.** `check.py`: arm in GUIDED, take off to 10 m, hover
  10 s, fly north at 5 m/s, land. Every reported number comes from MAVLink.
  Parameters reach SITL through the launch defaults file only ([F1]), and the
  report's `fc_params` lists the flight-controller ones. `check.problems`
  judges height, drift, EKF error, speed and the body-rate swing in the hover.
- **[X7] Plant A/B check.** `plant_check.py`: the same open-loop motor
  scripts run on the reference plant and on the plant under test, and the
  motion must agree inside `LIMITS`.

Added on 2026-12-21 (decision SIM-D19), Provisional like the rest:

- **[X8] Balloon.** `balloon.py`: a free balloon as a second body. Net
  lift, a sphere's drag against the same wind as the vehicle, and the air
  that moves with it as added mass. `ReferenceBalloon` integrates it with no
  engine.
- **[X9] Sensor step.** `sensor.py`: from a rendered picture to the real
  camera's: one frame each 15th physics step, auto exposure as a gain,
  noise of 3 counts, values cut at 0 and 255. Seeded by frame.
- **[X10] Scenes.** `scenes.py` and `scene_usd.py`: a field, a forest and a
  very large warehouse, each with its lights, from 50 lux to 100,000 lux. A
  scene is a place, a light and a seed, and has an ID. The places are plain
  shapes in plain colours.
- **[X11] World.** `world.py`: the vehicle, the balloon and the camera in one
  step. Each frame holds where the balloon lies in the picture of the
  measured lens (`cal_20261221` with its distortion).

Added on 2026-12-28 (decision SIM-D21; first runs in SIM-F48), Provisional like
the rest:

- **[X12] Closed loop and sweep.** `loop.py`: `FullsimLoop` is the harness's
  `ClosedLoop` ([S0]) with one change: SITL runs `--model JSON` against the
  force model on the reference plant, in place of SITL's own physics. The
  companion software, the scenario scripts, the camera boxes, the recording,
  the replay and the scorecard are the harness's, unchanged. A `Variation`
  scales mass, inertia, thrust, torque, motor lag and the two drags and moves
  the centre of mass. Each run writes `plant.json` beside the scorecard: the
  vehicle, its model ID, the variation, the FC settings and the bridge's
  counters. `sweep.py` reads a plan file of ranges and flies the nominal
  case, each range at its low and high end, each other camera timing, and
  seeded random cases inside all ranges at once. A plan may also hold a grid:
  every combination of listed values, where the camera's frame rate and
  latency are two names only a grid takes (SIM-F49). It uses probe seeds
  only. A sweep is a development result and never a gate run. A run's own
  `passed` does not look at the miss, so read `no_miss`, `no_crossing` and
  `closest_max_m` in the summary beside it (XF-27).

Added on 2026-12-29 (decision SIM-D22), Provisional like the rest:

- **[X12], more.** (a) `loop --external`: the same loop against a bridge that
  already runs in another process (`serve`), on the same instance. With
  `serve --plant isaac` that is the loop in PhysX. The other process owns the
  physics: both must be started with the same vehicle, variation and
  `--physics-hz`, and nothing checks it (XF-31). `plant.json` then says
  `"plant": "external"`. (b) The sweep's grid takes three more names:
  `camera_latency_jitter_ms`, `camera_latency_jitter_max_ms`, and
  `wind_from_rel_deg`, the direction the wind comes from against the bearing
  from the start point to the target (0 from the target's side, 180 from
  behind, 90 from the right). Without it the direction is drawn from the seed
  as before. (c) Each run writes `pass.json` beside `plant.json`, from the
  run's truth samples: the vehicle's place and speed at the commit, and the
  closest approach of the whole approach with its time against the commit.
  The sweep's table and summary carry them (XF-29).
- **[X13] Pictures into percepd.** `percepd_feed.py`: a simulator frame's
  picture goes through the unchanged `percepd` pipeline to a [P1] detection
  packet, on the simulator's clock, and `percepd-check` compares the boxes
  with the truth boxes: the balloon found in 95 % of the frames where it is
  wholly in view, a centre error of at most 3 px in the median and 10 px in
  the worst frame. The detector is `RedBalloonBackend`, the box of the
  picture's red pixels. It is a stand-in for the simulator's red balloon and
  is not the flight detector. `--plant reference` paints the balloon on a
  plain sky and needs no GPU; `--plant isaac` uses the rendered pictures.

Added on 2026-12-29 (decision SIM-D23; first flights in SIM-F56), Provisional
like the rest:

- **[X12], more.** (d) Each run writes `hit.json` beside `pass.json`: `hit` is
  true when the vehicle's reference point (the position SITL reports) came
  inside the balloon's sphere between the engage and the end of the pass,
  `hit_in_pass` when that was at or after the commit. It ignores the vehicle's
  own size, so it is the cautious reading; the truth samples come 50 times a
  second. The sweep's summary counts `hits`, `hits_in_pass` and `hit_unknown`.
  `pass.json` and `results.csv` keep their form. (e) `PlantSpec.sitl_params`,
  `loop --sitl-param NAME=VALUE` and grid names `sitl:SIM_NAME` give SITL more
  of ArduPilot's own `SIM_*` sensor errors for one run, through the launch
  defaults file ([F1]). (f) The harness ends a run on a wall-clock limit that
  assumes the pace of `--speedup`. `wall_scale` multiplies that limit (`loop
  --wall-scale`, a plan key); with pictures it is 8 unless given.
- **[X14] The detector in the loop, on painted pictures.** `loop --pictures
  painted`: `picture_camera.py` keeps the harness camera's timing, drops,
  dropout windows and truth, and replaces only the boxes. Each frame is
  painted (sky and ground from the true attitude, every scene object as a red
  ellipse through the true camera and its lens), goes through the [X9] sensor
  step, the unchanged `percepd` pipeline with a detector, and the wire form of
  the [P1] packet, and that packet feeds the companion core. The harness's box
  noise is not applied: the picture and the detector make the box error. The
  detector is `RedBlobBackend`, one box for each connected red region. It is a
  stand-in and not the flight detector; `--detector onnx --model FILE` takes
  the ONNX detector instead (one flight, a hit: SIM-F58). The simulation waits for the
  picture: a lock holds the local bridge's physics while a frame is painted
  and detected, so the camera's configured latency is the only delay the
  vehicle sees. Local reference plant only. `plant.json` gains the picture
  settings, and `detect.json` says in how many frames the target was wholly in
  view and found, the centre error in pixels, the boxes that match no object,
  and the wall time of each stage.
- **[X15] Timed simulator faults.** `loop --fault
  TRIGGER+DELAY_MS:SIM_NAME=VALUE:HOLD_MS` (`faults.py`): the delay counts
  from the first mission-state packet of `prime`, `search`, `engaged` or
  `commit`; after the hold the launch value is written back. The write is a
  MAVLink `PARAM_SET` on the harness's own pilot link (SERIAL0), for `SIM_*`
  names only, which exist only in the simulator. The companion's link still
  never writes a parameter ([F1]). `faults.json` holds each write with its
  trigger, send and confirmation times in simulated ms, and what the FC said
  (`STATUSTEXT`) from the first write on. Each run starts SITL with fresh
  parameter storage, so a fault stays inside its run.
- **[X16] The readiness run.** `readiness.py`: a plan file of named suites,
  each a scenario, a number of probe seeds, optional pictures, values, camera
  timing and faults, and what it is expected to show. `hit`: every run lands,
  passes its scorecard and replays, and `hit_in_pass` is true in at least
  `min_hits` runs. `safe`: every run lands, passes and replays (the scenario's
  own checks judge the vehicle). `report`: numbers only. A suite with a fault
  the FC did not confirm fails. `readiness.json` and `readiness.md` hold the
  verdicts, the runs and the plan's `not_covered` lines; `ready_in_sim` is
  true when no `hit` or `safe` suite failed and all suites flew. It is a
  development result on probe seeds, never an acceptance result.
- **[X17] The process rehearsal.** `rehearsal.py`: `rehearse` starts the real
  `companiond` process against SITL at speedup 1 on the reference plant. A
  separate camera process feeds painted pictures through `percepd` with the
  red-blob stand-in and sends [P1] detections over loopback UDP. The scripted
  operator sends [P5] commands and receives acks; a ground-page poll of
  `/state` supplies the heartbeat. The processes share the host's monotonic
  clock. Unlike [X14], physics does not wait for the detector.
  `rehearsal.json` lists the verdict and problems. It checks mission event
  order, landing and disarm, a camera report, UDP send errors, a ground
  heartbeat and a pace of at least 0.9 in the slowest 2 s window. S2 alone
  requires `hit_in_pass` (XF-38). `companiond` must exit with status 0 on
  SIGTERM and leave a complete `flight.jsonl` with the same mission packet
  count as UDP and exact replay ([R3]). A UI token found in the recording or
  `companiond.log` is removed and fails the run.
- **[X18] Rendered pictures in the loop, on the external bridge.**
  `picture_service.py`: with `serve --pictures` the bridge process also
  answers on a loopback TCP port (18507 plus 10 for each instance). The loop
  sends the true camera once (`hello`), then for each frame the vehicle's true
  pose at the capture time and the objects to show (`frame`), gets one RGB
  picture back, and says when it has finished with it (`release`). Between
  `frame` and `release` the bridge does not advance physics; it still answers
  SITL's repeated frames. A client that goes away, or 10 s without a release,
  frees the physics and is counted. Two picture makers stand behind it:
  `painted` (the painter of [X14]; `serve --plant reference --pictures`, no
  GPU) and `isaac` (a free camera with the lens of `hello` at the requested
  pose in the scene of `--scene`, and one red ellipsoid for each object).
  `loop --external --pictures rendered` uses the service in place of the local
  painter; the sensor step, `percepd`, the wire form and `detect.json` are
  those of [X14]. `detect.json` still compares with the projected ellipse, so
  its centre error says how well the picture agrees with the camera model.
  False boxes (clutter) are not shown on this route. `plant.json` holds the
  service's `hello` reply; the wall-clock scale is 40 unless given. The
  `isaac` maker ran on an L40S (SIM-F60, SIM-F62, XF-41).

Vehicle files: `cone_x` is the first one, with placeholder motors; it is the
one that flew on the reference plant. `cone_x_tmotor` has T-Motor's table,
0.734 kg and the published propeller numbers (SIM-F34). Its `fc_params` hold the
control entries of the real FC's baseline file, so the simulated FC flies what
the real one will. Without them it oscillated and climbed far above the
commanded height on both plants (SIM-F45). The cause was SITL's default gyro
filter of 20 Hz and not the rate gains, which stay at the firmware's defaults
(SIM-F46).

## Commands

From `v2/`, on Linux x86-64 (the pinned SITL binary needs it):

```bash
# the scripted flight on the reference plant (about 40 s)
uv run python -m skyweave2.drone.fullsim check --seed 1

# with wind: air that moves east at 4 m/s, gusts of 1 m/s, no landing (XF-8)
uv run python -m skyweave2.drone.fullsim check --seed 1 --wind-ned 0 4 0 --gust-sigma 1 --no-land

# one closed-loop run of a harness scenario on the reference plant ([X12])
uv run python -m skyweave2.drone.fullsim loop --scenario S2 --seed 1 --vehicle cone_x_tmotor --out out/loop

# the sweep over the assumptions: list the cases, then fly them
uv run python -m skyweave2.drone.fullsim sweep --seed 1 --plan configs/fullsim_sweep_first.yaml --list
uv run python -m skyweave2.drone.fullsim sweep --seed 1 --plan configs/fullsim_sweep_first.yaml --out out/sweep --jobs 4

# the camera grid: 6 frame rates by 6 latencies (SIM-F49)
uv run python -m skyweave2.drone.fullsim sweep --seed 1 --plan configs/fullsim_sweep_camera.yaml --out out/camera --jobs 4

# the follow-up plans (SIM-D22): the edge of the camera grid with 10 seeds,
# latency jitter, and the wind by direction
uv run python -m skyweave2.drone.fullsim sweep --seed 1 --plan configs/fullsim_sweep_camera_edge.yaml --out out/camera-edge --jobs 4
uv run python -m skyweave2.drone.fullsim sweep --seed 1 --plan configs/fullsim_sweep_camera_jitter.yaml --out out/camera-jitter --jobs 4
uv run python -m skyweave2.drone.fullsim sweep --seed 1 --plan configs/fullsim_sweep_wind.yaml --out out/wind --jobs 4

# the loop against a bridge in another process; start the bridge first
uv run python -m skyweave2.drone.fullsim serve --plant reference --seed 1 --vehicle cone_x_tmotor --instance 41
uv run python -m skyweave2.drone.fullsim loop --external --scenario S2 --seed 1 --vehicle cone_x_tmotor --instance 41 --out out/loop-external

# the simulator's pictures through percepd, painted pictures, no GPU and no SITL ([X13])
uv run python -m skyweave2.drone.fullsim percepd-check --seed 1 --out out/percepd-check

# the touch pass with the detector in the loop on painted pictures ([X14])
uv run python -m skyweave2.drone.fullsim loop --scenario S2 --seed 1 --vehicle cone_x_tmotor --pictures painted --out out/loop-pictures

# the same with a GPS jump of about 8 m for 5 s, 1 s after the engage ([X15])
uv run python -m skyweave2.drone.fullsim loop --scenario S2 --seed 1 --vehicle cone_x_tmotor --pictures painted --fault engaged+1000:SIM_GPS1_GLTCH_X=0.000072:5000 --out out/loop-glitch

# the readiness run: list the suites, then fly them ([X16])
uv run python -m skyweave2.drone.fullsim readiness --seed 1 --plan configs/fullsim_readiness_e1_touch.yaml --list
uv run python -m skyweave2.drone.fullsim readiness --seed 1 --plan configs/fullsim_readiness_e1_touch.yaml --out out/readiness --jobs 3

# [X17] one rehearsal at a time (fixed UDP ports); use a fresh output directory
uv run python -m skyweave2.drone.fullsim rehearse --scenario S2 --seed 1 --vehicle cone_x_tmotor --out out/rehearsal

# tests
uv run pytest tests/drone/test_x_fullsim.py tests/drone/test_x_fullsim_world.py   # fast
uv run pytest tests/drone/test_x_fullsim_loop.py tests/drone/test_x_fullsim_sweep.py   # fast, one slow test
uv run pytest tests/drone/test_x_fullsim_loop_external.py tests/drone/test_x_fullsim_percepd.py   # fast, one slow test
uv run pytest tests/drone/test_x_fullsim_sitl.py       # slow, needs SITL
```

The commands that need Isaac Sim (`plant-check --plant isaac`, `serve
--plant isaac`, `isaac-smoke`) are in "GPU day".

## The vehicle file

`vehicles/cone_x.yaml` is the cone-tower X quad. Replace a value when data
arrives, and change its label and source in the same edit.

| Data you supply | Parameter |
| --- | --- |
| Weight | `mass_kg` |
| Inertia from CAD (full 3 x 3) | `inertia_kg_m2` |
| Centre of mass from CAD | `com_m` |
| FC position on the frame | `imu_pos_m` |
| Motor positions, tilt | `motor_pos_m`, `motor_axis` |
| Thrust stand table: command, speed, thrust, torque | `motor_table`, `ref_voltage_v` |
| ESC range where thrust changes | `cmd_min`, `cmd_max` |
| Motor step test (spin-up, spin-down time) | `motor_tau_up_s`, `motor_tau_down_s` |
| Rotor inertia (prop + bell) | `rotor_inertia_kg_m2` |
| Thrust loss with airspeed | `prop_pitch_m`, `inflow_gain` |
| Rotor drag | `rotor_drag_coef` |
| Body drag per axis, and where it acts | `body_cda_m2`, `cp_pos_m` |
| Rotation damping | `rot_damping_nm_s` |
| Battery | `batt_v_full`, `batt_v_empty`, `batt_capacity_ah`, `batt_resistance_ohm`, `drive_efficiency` |

`motor_table` rows are `[command, speed rad/s, thrust N, torque N m]` at
`ref_voltage_v`. `command` is 0 at `cmd_min` and 1 at `cmd_max`.

### Flight-controller settings

`fc_params` (optional) holds the ArduCopter parameters of the flight controller
that flies this vehicle: rate gains (`ATC_RAT_*`), `MOT_*` and so on. Each entry
has a value, a label and a source, like a parameter above:

```yaml
fc_params:
  ATC_RAT_RLL_P: {value: <number>, label: Provisional, source: <where it came from>}
```

The check starts SITL with the operator's entries (`harness/environment.py`,
`CONE_X`), and an entry here replaces the one of the same name. The report's
`fc_params` lists what went in. These settings are for the simulator only. The
real flight controller's file is `v2/deploy/fc/`.

`cone_x_tmotor` carries 22 control entries of that file (motor spin and thrust
curve, gyro and rate filters, acceleration limits, the vertical acceleration
gains), and a test keeps their values equal to the file's. It also pins the yaw
gains to the firmware's 0.18 and 0.018, because SITL's `copter.parm` puts 0.3
and 0.02 there and the real FC has no such file. `cone_x` has no entries: it is
the reference and keeps its ID.

`SIM_*` names are refused here (they go under `sitl_params`), and so is a name
that is not in `vehicles/fc_params_copter_4_7_0.txt`. That list was read from the
binary as the check starts it, and ArduPilot does not list names behind a switch
that is off (finding XF-18).

### Sensor errors

With the JSON backend, ArduPilot makes the barometer, GPS and compass
readings itself and adds its own IMU errors. Those errors are `SIM_*`
parameters. Put them in the vehicle file under `sitl_params`; they go into
the launch defaults file. Only names that the pinned 4.7.0 binary has are
accepted (`vehicles/sim_params_copter_4_7_0.txt`, read from the binary).

| Data you supply | `SIM_*` names (4.7.0) |
| --- | --- |
| Gyro noise, bias, scale | `SIM_GYR1_RND`, `SIM_GYR1_BIAS_X/Y/Z`, `SIM_GYR1_SCALE_X/Y/Z` |
| Gyro drift | `SIM_DRIFT_SPEED`, `SIM_DRIFT_TIME` |
| Accelerometer noise, bias, scale | `SIM_ACC1_RND`, `SIM_ACC1_BIAS_X/Y/Z`, `SIM_ACC1_SCAL_X/Y/Z` |
| Vibration from the motors | `SIM_VIB_MOT_MAX`, `SIM_VIB_MOT_MULT`, `SIM_VIB_FREQ_X/Y/Z` |
| IMU temperature effect | `SIM_IMUT_START`, `SIM_IMUT_END`, `SIM_IMUT_TCONST` |
| Barometer noise, drift, delay | `SIM_BARO_RND`, `SIM_BARO_DRIFT`, `SIM_BARO_DELAY` |
| Barometer error from airflow | `SIM_BARO_WCF_FWD/BAK/RGT/LFT/UP/DN` |
| GPS rate, delay, noise, drift | `SIM_GPS1_HZ`, `SIM_GPS1_LAG_MS`, `SIM_GPS1_NOISE`, `SIM_GPS1_ACC`, `SIM_GPS1_DRFTALT`, `SIM_GPS1_VERR_X/Y/Z` |
| GPS glitch, antenna position | `SIM_GPS1_GLTCH_X/Y/Z`, `SIM_GPS1_POS_X/Y/Z` |
| Compass noise, motor interference | `SIM_MAG_RND`, `SIM_MAG_MOT_X/Y/Z`, `SIM_MAG_DELAY` |
| Loop timing jitter | `SIM_TIME_JITTER`, `SIM_LOOP_DELAY` |

What each parameter does exactly was not read in the ArduPilot source for
this work. Read `libraries/SITL/SITL.cpp` at tag Copter-4.7.0 before a value
goes in. Do not set `SIM_IMU_POS_*` and `imu_pos_m` together: both move the
IMU. IMU latency has no `SIM_*` parameter in this list (finding XF-4).

Camera errors and frame processing time are not here. The existing
`harness/camera_sim.py` has them for synthetic boxes. Rendered frames come
with the Isaac Sim plant.

## Result on the reference plant (2026-12-18, this machine, no GPU)

`check --seed 1`, calm air, SITL speedup 5, pinned ArduCopter 4.7.0:

- Completed: arm, takeoff, hover, cruise, land, disarm.
- Hover: altitude 9.94 to 9.99 m, drift 0.04 m, mean motor PWM 1391 us,
  largest EKF position error 0.05 m.
- Cruise: 5.11 m/s north for a 5 m/s setpoint, pitch -14.6 deg.
- Bridge: 118 901 frames, 0 repeated, 0 skipped, 0 restarts.
- ArduPilot's truth (`SIM_STATE`) and the plant's own position agreed to
  10 mm after 40 m of flight (`SIM_STATE` resolves about 11 mm).
- SITL listed every reply field as parsed, with battery and wind.
- 99 s of flight took 38 s on 4 CPU cores (about 2.5 times real time).
- With air that moves east at 5 m/s and 0.5 m/s gusts (seed 11): the hover
  held within 0.32 m with a mean roll of -11.8 deg (it leans into the wind).

These are Modeled numbers from Provisional inputs. They show that the chain
works. They say nothing about the real vehicle.

## GPU day

Needed (Isaac Sim 6.3 requirements page, read 2026-12-18): Linux x86-64
(Ubuntu 24.04), NVIDIA RTX GPU with 16 GB VRAM or more, 32 GB RAM, Isaac Sim
6.3 with its own Python 3.12. This repo is pinned to Python 3.10, so two
environments run side by side: Isaac Sim's for the bridge, the plant and
the pictures, this repo's for SITL and the pilot script. The Isaac side
imports this package from source and needs only numpy and PyYAML.

The [Brev setup scripts](../../../../docker/isaac/README.md) reproduce the
host and container setup in SIM-F40. SIM-F41 records the first PhysX A/B run.
The earlier plain USD stage checks are in SIM-F36.

Do the steps in order. Each one isolates one kind of fault. Stop at the
first step that fails and read its table.

### 0. The machine (a rented GPU instance)

Samuel accepted NVIDIA's licence for Isaac Sim on 2026-12-21 (SIM-D19), so
`ACCEPT_EULA=Y` may be set on his machine. Make the instance in VM mode (a
container runs inside it), with one RTX GPU. The account, its log-in and its
payment are his.

```bash
nvidia-smi                      # the GPU; NVIDIA's page asks for driver 595.58.03 on Linux
lscpu | grep -E "Model name|^CPU\(s\)"
docker pull nvcr.io/nvidia/isaac-sim:6.3.0
```

Docker needs the NVIDIA Container Toolkit; check with `docker run --rm
--runtime=nvidia --gpus all nvcr.io/nvidia/cuda:12.8.0-base-ubuntu24.04
nvidia-smi`. If the container does not see the GPU, add `--runtime=nvidia`.

Clone the repository (it is public) on the branch that holds this code, then
start the container with the source and an output folder inside it. The
container runs as user 1234, so each folder it writes to must belong to that
user. The cache folders keep the shaders between runs (the first start
compiles them and can take 5 to 15 minutes). The mounts are those of
NVIDIA's 6.3.0 container page, read 2026-12-27.

```bash
git clone --branch claude/sim-data-capture https://github.com/SamuelMcClanahan/skyweave.git ~/skyweave
```

```bash
D=~/docker/isaac-sim
mkdir -p $D/cache/main $D/cache/computecache $D/cache/kit $D/logs $D/config $D/data $D/pkg ~/sim-out
sudo chown -R 1234:1234 $D ~/sim-out
docker run --name isaac --rm -it --gpus all --network host -u 1234:1234 \
  --entrypoint bash -e ACCEPT_EULA=Y \
  -v $D/cache/main:/isaac-sim/.cache -v $D/cache/kit:/isaac-sim/kit/cache \
  -v $D/cache/computecache:/isaac-sim/.nv/ComputeCache \
  -v $D/logs:/isaac-sim/.nvidia-omniverse/logs -v $D/config:/isaac-sim/.nvidia-omniverse/config \
  -v $D/data:/isaac-sim/.local/share/ov/data -v $D/pkg:/isaac-sim/.local/share/ov/pkg \
  -v ~/skyweave/v2/src:/work/src:ro -v ~/sim-out:/work/out \
  nvcr.io/nvidia/isaac-sim:6.3.0
```

Inside the container, every command below starts the same way:

```bash
cd /isaac-sim && export PYTHONPATH=/work/src
./python.sh -c "import yaml, numpy; print(numpy.__version__)"   # both must import
```

`--network host` lets SITL on the same machine reach the bridge on UDP 9002
(+10 per instance). No port is opened to the internet for any step here.

### 1. Plant A/B check

```bash
./python.sh -m skyweave2.drone.fullsim plant-check --plant isaac --seed 1 --vehicle cone_x_tmotor
```

It prints one table: 4 scripts (climb, yaw, pitch, roll) by 4 quantities.
All rows must say PASS; the command's status is 0 then and 1 if not
(`echo $?`). How to read a failure:

| Symptom | Likely cause in `isaac_plant.py` |
| --- | --- |
| Import or attribute error | an API name differs in the installed version |
| `climb` position wrong by a constant factor | the step is not `1 / physics_hz`, or the force lasts more than one step |
| `climb` a little low from the first step | the update after `play` stepped physics, or the settle is too short |
| `yaw` rate wrong by 57.3 | angular velocity is in deg/s |
| `pitch` and `roll` rates right in size, wrong over time | angular velocity is in the body frame, not the world frame |
| `pitch` and `roll` swapped or sign-flipped | quaternion order, or a frame conversion |
| Slow loss of rotation rate | PhysX damping is still on |

Run it twice. The two tables must be the same to the last digit (the scene
asks PhysX for its deterministic mode, on the CPU).

### 2. Pictures

```bash
./python.sh -m skyweave2.drone.fullsim isaac-smoke --seed 1 --vehicle cone_x_tmotor \
  --scene field/overcast --out /work/out/field-overcast
```

The vehicle sits on the ground with its motors at PWM 1000. A balloon starts
6 m above it and rises. The run writes `report.json` and three pictures.
The command ends with status 1, and a `FAIL:` line for each reason, when a
frame is missing or has no picture, when the balloon is not found in 95 %
of the frames where the truth box has it in view, or when the distance from
the red balloon to the truth box is over 3 px in the median or 10 px in the
worst frame (`isaac_world.judge`; the limits are Provisional). The mean
level is reported and not judged. Look at the pictures first (the `cone_up`
camera looks at the sky and must show a red disc). Then read the report:

| In the report | Right | If not |
| --- | --- | --- |
| `frames_with_balloon_seen` | 160 of 160 | 0: the camera looks the wrong way (mount rotation), or the picture is black (lights) |
| `red_minus_truth_px_median` | under 3 | a constant offset of tens of pixels: lens, principal point or mount; mirrored motion: an axis sign |
| `red_minus_truth_px_max` | near the median | grows as the balloon moves: the picture is one render late (`IsaacCamera.capture` renders twice for this, SIM-F42) |
| `raw_mean_median` | 50 to 150 | `scene_usd.exposure` does not fit the scene. All lights are brought to one level on purpose (SIM-F42) |
| `speed_against_real_time` | a number to record | under 0.1: render less often, or at a lower sample count |
| balloon `range_m` over time | rises at 2.25 m/s | the balloon's load is not applied each step, or its gravity is on |

With `--assets /work/assets` the forest gets NVIDIA's tree models and ground,
and `sun_high` a photographed sky (SIM-F44). Get them once with
`v2/docker/isaac/fetch-assets.sh` on the host (2.2 GB). Never commit them:
their licence bars hosting them again. Run one Isaac Sim at a time: two on one
cache folder hung (SIM-F42).

Then run the other places and lights (`forest/sun_low`,
`warehouse/indoor_dim`, and so on; `scenes.all_scenes` lists 13) and write
down each `raw_mean_median`.

### 3. Flight check

SITL needs the pinned ArduCopter 4.7.0 on the same machine, in this repo's
Python 3.10 environment (contract [F1]). On the host:

```bash
v2/docker/isaac/setup-sitl.sh                        # once
cd v2 && .venv/bin/python -m skyweave2.drone.fullsim check --seed 1 --speedup 1  # no GPU
docker/isaac/fly.sh cone_x ~/isaac-cone_x.json       # the same flight in PhysX
```

`fly.sh` starts `serve --plant isaac` in the container and `check --external`
on the host. Compare the two reports: the runs of 2026-12-28 are in SIM-F45.
The command ends with status 1 and a `FAIL:` line when the flight does not
finish, or when height, drift, EKF error or speed is outside the limits of
`check.problems`. An oscillation shows in the hover as `rate_p2p_max_dps`, the
largest peak-to-peak body rate of the three axes, and as `pwm_p2p_max_us`, the
largest swing of one motor. Over 30 deg/s or over 100 us fails (Provisional,
SIM-F45, SIM-F46): a slow oscillation shows in the rate, a fast one in the motors.
Neither gives the frequency (the samples come at 20 Hz and 10 Hz): read the FC
log for that.

### 4. The loop in PhysX, and pictures into percepd

Built and first run on 2026-12-29 (SIM-D22, SIM-F52). On the host:

```bash
cd v2 && docker/isaac/loop.sh cone_x_tmotor ~/loop-physx
```

`loop.sh` starts `serve --plant isaac` in the container and `loop --external`
on the host, as `fly.sh` does for the check. The flight of SIM-F52 (S2, seed
1) landed and passed at `--speedup 1`, at about a fifth of real time, and a
second flight gave the same digits. The harness's wall-clock limit follows
`--speedup`; if a slower machine hits it, give a lower `--speedup` (XF-31).
More arguments of `loop` go after the output folder, for example
`--camera-fps 30 --camera-latency-ms 700`. Read `plant.json`, `pass.json` and
the scorecard together.

In the container, the rendered pictures through percepd:

```bash
./python.sh -m skyweave2.drone.fullsim percepd-check --plant isaac --seed 1 \
  --vehicle cone_x_tmotor --scene field/overcast --out /work/out/percepd-field-overcast
```

It ends with status 1 and a `FAIL:` line when the balloon is not found or the
boxes are off (clause [X13]). All 13 scenes passed on 2026-12-29 (SIM-F52);
`docker/isaac/run.sh` with the same arguments runs it from the host, and
`--assets /work/assets` gives the forest its tree models.

### 5. Rendered pictures in the loop ([X18])

Built on 2026-12-29 (SIM-D23). Both the painted maker (SIM-F56) and the
Isaac maker (SIM-F60, SIM-F62) have flown. On the GPU machine, in this order:

```bash
cd v2
# the pictures alone, as in step 4
docker/isaac/run.sh -m skyweave2.drone.fullsim percepd-check --plant isaac \
  --vehicle cone_x_tmotor --seed 1 --scene field/overcast --out /work/out/x18-percepd
# the touch pass in PhysX on rendered pictures
docker/isaac/loop.sh cone_x_tmotor ~/x18-isaac --pictures rendered --scene field/overcast
```

Then read `plant.json` (`"pictures": "rendered"`, `picture_service.kind` is
`isaac`), the scorecard, `hit.json` and `detect.json` of the run together. A
frame costs two renders, so a flight takes tens of minutes. The default exit
status checks landing and replay. A zero exit can accompany a failed scorecard
(XF-43). Add `--strict` to require a passing scorecard as well. Read the
contact result separately, including when it is null.

### 6. Scope of the results

YOLOX ran on painted pictures (SIM-F58) and Isaac renders (SIM-F60, SIM-F62).
The separate process rehearsal used the red detector on painted pictures.
The up-looking pass of E2b remains outside the approved scope.

## Findings (logged, not built around)

- **XF-1** Ground contact in the reference plant is a flat stop at
  `down = 0`: friction ends a slide and the frame settles level. Bounce and
  tip-over do not exist there. PhysX has them. A first version set the
  attitude level in one step at touchdown; on a landing in wind ArduPilot's
  EKF then reported a GPS glitch and reset its yaw. The settle now takes
  about 0.15 s and reports the body rates that go with it.
- **XF-2** The thrust-loss model is a straight line in axial airspeed, with
  a hard limit of 1.3 in a descent. A fast descent through the vehicle's own
  wash is not modelled.
- **XF-3** Wind has no change with height and no change with position. A
  gust is the same everywhere. The synthetic targets of the E2 harness do
  not see this wind.
- **XF-4** No model yet for: IMU latency, ESC command delay, battery voltage
  curve shape (it is a straight line), temperature, ground effect, and the
  current of the companion computer.
- **XF-5** Closed 2026-12-28 by [X12]: the closed-loop harness flies this
  simulator through a subclass in `loop.py`. The harness's worlds and [S12]
  did not change, and no JSON airframe was added to them.
- **XF-6** No tool yet reads a real flight log and compares it with this
  model (the replay and fit step of the sim-to-real loop).
- **XF-8** On the reference ground, a landing in a 5 m/s wind does not
  disarm. Seen 2026-12-18: the vehicle stood on the ground in LAND with the
  motors near minimum, and `NAV_CONTROLLER_OUTPUT.nav_roll` grew to -29 deg.
  The reference ground holds the vehicle level and in place, so the lean
  that the position controller asks for never has an effect, and ArduCopter
  does not call a landing complete while that request is large (my reading
  of its land detector, not checked in the 4.7.0 source). Calm-air landings
  disarm. The wind test ends in the air (`--no-land`). Whether PhysX
  contact changes this is open.
- **XF-7** Isaac Sim 6.x deprecated `isaacsim.core.api` (`World`) and
  `isaacsim.sensors.camera`. The adapter uses the Core Experimental API,
  the simulation and rendering managers, and the experimental RTX camera.
  Their calls were read in the v6.3.0 source on 2026-12-21 (SIM-F36). The
  runs of 2026-12-28 settled the points that the source left open (SIM-F41,
  SIM-F42).
- **XF-9** The pictures have no motion blur and no exposure time: a
  render is an instant. The real camera exposed for about 9 ms indoors
  (SIM-F24). The renderer's settings for this were not confirmed.
- **XF-14** All lights of one kind of place now give the same mean level, so
  `dusk`, `overcast_dark` and `overcast` differ only in name, and so do the
  three indoor lights. In the real camera a dim scene has more noise (gain) and
  more blur (exposure time). No bench record of noise against gain exists, so
  `sensor.py` does not model it. Until it does, no result here says anything
  about dim light.
- **XF-15** From the clearing, the camera that looks straight up sees no tree:
  the nearest stands 25 m away. Trees enter the picture when the vehicle leans
  or leaves the clearing. The smoke run in the forest therefore checks the sky.
- **XF-16** With NVIDIA's models the crowns are wider than the spec's (which stay
  as hidden colliders), so the vehicle can fly through leaves that it sees. The
  leaves are opaque: against the sky they look darker than real leaves.
- **XF-17** The smoke run finds the balloon by its red pixels. In a low sun the
  lit side turns white, and the red part's middle moves 3 to 4 px away from the
  sun. The balloon's whole outline stays within 1 px of the truth box.
- **XF-10** The renderer runs with its default settings (real-time path
  tracing, DLSS). DLSS uses earlier frames, so a fast small target may
  smear or lag in the picture. The smoke report's pixel error shows it.
- **XF-11** Closed 2026-12-28: neither the 1,316 trees nor the warehouse's 104
  lamps slow a frame much. A frame costs two renders, and a run with pictures
  goes at about 0.07 of real time in every scene.
- **XF-12** The camera sits at the vehicle's centre of mass in the
  simulator (`camera_pos_b` is zero). Its place on the tower is not
  recorded.
- **XF-13** The balloon in PhysX is a rigid sphere with a collider. A hit
  moves it like a 12 g ball; it does not pop and does not deform.
- **XF-19** A vehicle without `fc_params` flies SITL's own defaults: a 20 Hz gyro
  filter, and from `copter.parm` yaw gains of 0.3 and 0.02. `cone_x` does, and
  flies cleanly. For the more powerful `cone_x_tmotor` the 20 Hz filter alone was
  enough for an 11 Hz oscillation (SIM-F46). A new vehicle file should take the
  real FC's control entries from the start.
- **XF-20** The check does not see an oscillation that grows slowly and stays
  under both limits. Seen once, 2026-12-28: yaw at 6.5 times the default gain,
  25 deg/s and 50 us at the end of the hover.
- **XF-18** `fc_params` refuses some names that ArduCopter 4.7.0 does have,
  because ArduPilot does not list names behind a switch that is off. Seen
  2026-12-28: with `INS_HNTCH_ENABLE` 1 the binary lists 8 more
  (`INS_HNTCH_FREQ` and so on). A vehicle that needs the notch filter needs a new
  list first.
- **XF-21** A run of the loop writes the harness's scorecard and `run.json`
  unchanged, and both still name the backend `ardupilot-copter-4.7.0-sitl`.
  Only `plant.json` beside them says that the reference plant flew, and with
  which vehicle and variation. Read the two together.
- **XF-22** A run repeats its outcome but not its digits. Seen 2026-12-28: the
  same 96 runs flown twice gave the same pass or fail each time, and miss
  distances that differ by 0.003 m in the median and 0.012 m at most
  (SIM-F48). Each run's own replay is exact. A difference of a centimetre or
  two between two cases is inside this.
- **XF-23** With the camera timing `cubie_cpu_hot` (0.7 frames a second,
  1334 ms late) the tracker drops every detection as attitude-degraded
  (V-D10) and the vehicle never acquires the balloon. Seen in all 21 such
  flights of the first sweep (SIM-F48).
- **XF-24** In a 5 m/s wind that is not from behind, one seed of S2 gains and
  loses the lock 15 times and never commits; the two seeds with the wind from
  behind pass with misses near 0.3 m (SIM-F48). Three flights, no cause found.
  Found 2026-12-29 (SIM-F54, XF-34): it is the wind from ahead.
- **XF-25** The loop flies the E1 software with its forward camera and the
  harness's camera boxes on the reference plant. It does not use the pictures,
  the detector, PhysX or the up-looking camera of the cone (E2-D2). Since
  2026-12-29 it can fly on painted pictures with a stand-in detector ([X14])
  and, built but not flown in Isaac Sim, on rendered pictures ([X18]).
- **XF-26** The sweep's wind is a mapping of one number: gusts of a tenth of
  the speed, a change time of 2 s, the direction drawn from the seed
  (`sweep.py`, Provisional). The first plan has three seeds for each case and
  ranges that Samuel has not confirmed.
- **XF-27** A run's own `passed` checks the order of the mission states and
  the safety floors. It does not check the miss. In the camera grid, 33
  flights passed that committed and never crossed the commit plane, up to
  2.0 m from the balloon (SIM-F49). The summary's `miss_p95_m` and
  `miss_max_m` cover only runs with a miss number; `no_miss` counts the
  rest, `no_crossing` those that committed, and `closest_max_m` is the
  largest closest approach. S2's own rule over a seed set counts a run with
  no crossing as an infinite miss.
- **XF-28** Where the camera's timing breaks the E1 touch pass on this model
  (SIM-F49, three seeds a cell, ideal boxes). It works at a latency of 200 ms
  and less from 2 frames a second, and at 400 ms from 5. At 700 ms and more
  the pass ends 0.2 to 2 m short of the balloon. At 2 frames a second the
  lock drops once in most flights and comes back after about 10 s. At
  1 frame a second no track is ever confirmed. "Short" is the wrong word:
  see XF-29.
- **XF-29** With a late picture the vehicle is not short of the balloon. It
  has passed it (SIM-F50, read from the recorded runs of the camera grid). The
  pursuit flies at 2.5 m/s on a picture that is one latency old, so the
  vehicle is 2.5 m/s times the latency nearer than the picture shows, and the
  commit needs a picture with the balloon 1.3 m away. At 700 ms the vehicle
  is 0.1 to 0.9 m past the balloon when the commit arrives, at 1000 ms 0.8 to
  1.8 m. It came within 0.06 to 0.21 m of the centre in every flight that
  commits, but before the commit, in `ENGAGED`. The scorecard counts from the
  commit on, so it reads "no crossing". `pass.json` holds the whole approach:
  `along_at_commit_m` (negative: past the target) and
  `closest_minus_commit_ms` (negative: closest before the commit); the
  sweep's summary counts such runs as `closest_before_commit`. Guidance does
  not move a picture's range forward by the vehicle's own motion since the
  capture. Whether it should is Samuel's decision; nothing is built for it.
  Flown 2026-12-29 with true positions: the edge sweep (SIM-F53: 108 of 250
  flights closest before the commit, every flight within 0.21 m) and one
  PhysX flight at 700 ms (SIM-F52: 0.19 m past at the commit). On this model
  the commit comes before the balloon while the latency plus one frame period
  stays under about 600 ms.
- **XF-30** `percepd-check` on the reference plant proves the chain and not
  the camera: its pictures are the truth box painted red on a plain sky, the
  same for every scene. Seen 2026-12-29 on the Mac: 160 of 160 frames found,
  centre error 0.23 px in the median and 0.57 px at most. The red detector
  joins every red pixel into one box, so a second red thing or a low sun
  (XF-17) moves it. Near the edge of the lens model a truth box can be very
  large; such frames are left out of the score. With rendered pictures all 13
  scenes pass (SIM-F52): 160 of 160 frames each, a median centre error of 0.3
  to 0.7 px, but 2.4 px in the field and 1.1 px in the forest with a low sun
  (limit 3 px). The ONNX option (YOLOX layout, all classes) has not run. The
  check has the vehicle on the ground and a rising balloon; no flight feeds
  it yet.
- **XF-31** The external loop trusts the caller. Nothing checks that the
  bridge process has the same vehicle, variation and physics rate, and a
  world's wind has to be given to `serve` by hand (`plant.json` then says
  `wind_applied_by: external`). `loop.sh` passes its extra arguments to the
  host side only. The harness starts SITL with a 60 s limit and ends a run on
  a wall-clock limit that assumes the pace of `--speedup`; PhysX at about a
  third of real time (SIM-F45) can pass both. `loop.sh` waits 3 minutes for
  the bridge, and a first start with cold shader caches takes longer. A
  second flight against the same `serve` process was tried with a made-up
  client only (the physics reset, one restart counted), not with SITL. In the
  flights of SIM-F52 (one seed, calm air, speedup 1, warm caches) none of
  these limits was hit.
- **XF-32** Edges of the new grid names. `wind_from_rel_deg` needs `wind_mps`
  in the same grid. A target straight above the start point has no bearing,
  and a relative direction is then refused. The check of a grid's camera
  values against the harness's rules uses the plan's first camera timing
  only. The harness caps the mean latency jitter at 1000 ms.
- **XF-33** Latency jitter breaks the lock on its own (SIM-F55, 5 seeds a
  cell). With a mean jitter of 100 ms at 30 frames a second, 2 of 5 flights
  never commit and 4 of 5 lose the lock at least once, at 200 ms and at
  400 ms latency. With 300 ms, 4 of 5 never commit in every cell. A steady
  camera at the same latencies flies the pass every time. The bench record
  `cubie_cpu_hot` has a jitter of 160 ms. The cause was not examined.
- **XF-34** A wind from ahead loses the lock with the forward camera
  (SIM-F54, 5 seeds a cell). From straight ahead 1, 4 and 5 of 5 flights
  never commit at 3, 4 and 5 m/s; from 45 degrees to either side 1, 1 and 2;
  from the side and from behind none of 75. The vehicle leans nose-down into
  the wind, the camera is fixed to the body, and the balloon leaves the top
  of the picture (seen in one flight). The cone's camera looks up (E2-D2),
  so this is a result for the E1 software only.
- **XF-35** The loop in PhysX repeats to the last digit (two flights,
  SIM-F52), where the reference-plant sweeps repeat an outcome and not its
  digits (XF-22). Whether the difference is the plant or the flights that run
  beside each other in a sweep was not examined.
- **XF-36** The stand-in detector joins red regions that touch. Every scene
  object is painted red, so when two objects overlap in the picture they come
  back as one box. Seen 2026-12-29 (SIM-F57): S6 breaks `zero_retargets` in 3
  of 3 flights with pictures and passes with boxes; the box centre was up to
  199 px from the target while the bird crossed the kite. With false boxes and
  a bird (P5) the centre error reached 37 px and the runs passed. What the
  flight detector does with two overlapping objects is not known.
- **XF-37** A painted picture is not a camera picture: a flat red ellipse on a
  plain sky over a plain ground with a straight horizon, no blur, no exposure
  time, no dim light (XF-9, XF-14). The loop's detection numbers (found in
  every frame, 0.3 px) say that the chain works and nothing about the
  detector. The harness's box noise is not applied on this route. Inside a
  dropout window nothing is painted, the false boxes neither, where the box
  camera still gives its false boxes.
- **XF-38** `hit` is geometry from truth: the vehicle's reference point inside
  the balloon's sphere, sampled 50 times a second. Nothing pops and nothing
  pushes back, and the vehicle's own size is ignored. A touch before the commit
  is a `hit` and not a `hit_in_pass` (seen at 5 pictures a second and 400 ms,
  3 of 3 flights, SIM-F57). A flight that must not hit can still pass within
  the radius: one of three FC-link blackout flights came to 0.49 m.
- **XF-39** A fault here is a `SIM_*` parameter, so what it does is ArduPilot's
  own simulator model, read in the source and not flown on a real FC. Seen
  2026-12-29 (SIM-F57, 3 flights each): the EKF rejects a GPS jump of 8 m and
  the FC reports it; with no GPS fix for 5 s, no compass for 5 s, or one motor
  at 70 % for 3 s the pass still hits and the FC says nothing on the pilot
  link; a barometer 3 m high for 5 s moves the pass to 0.8 m from the centre
  in 2 of 3 flights. With the "poor" sensor set from the start no flight
  began: the FC refused the GPS on the ground and never armed. With the poor
  values written when the search begins, 3 of 3 flights hit (SIM-F59).
  With bad frames (P6) 1 of 5 flights never commits:
  bursts of dropped frames that outlast the coast limit kill the track, each
  loss costs a new search and a new approve, and that flight lost it six
  times before its budget ran out.
- **XF-40** The [X17] SITL test passed on the Mac in the Linux container
  (SIM-F61, S2, second probe seed). `rehearse` accepts S1, S2 and S5 on probe
  seeds only, with the default forward camera: `companiond` cannot set the
  lens or mount. Exact replay checks one recording, not repeatability across
  runs (`repeatable: false`). The timing is the host's, not the Cubie's;
  clock alignment cannot see a delay shared by all truth samples in a window.
  This tests process integration, not rendered pictures, the flight detector,
  hardware or physical contact. It is Provisional, not acceptance evidence,
  and leaves `ready_in_sim` false (SIM-F57).
- **XF-41** The `isaac` picture maker of [X18] delivered rendered images on the
  L40S with both detectors (SIM-F60, SIM-F62). The field/overcast results
  demonstrate the full image path for one scene. Still open are the first
  capture after the timeline starts,
  whether the second render shows the new pose and visibility, and whether RTX
  takes a changed lens when a client connects again. A render call that never
  returns blocks the bridge. The picture shows the scene and the ellipsoids
  at the capture time; the PhysX vehicle and its own balloon body are not in
  it. False boxes are not shown on this route.
- **XF-42** Pace. The harness's wall-clock limit assumes the pace of
  `--speedup`; a picture run gets 8 times the limit and a rendered run 40
  (`wall_scale`, Provisional). In the emulated container on the Mac the sensor
  step alone takes 86 ms a frame. The readiness plan runs its suites without
  the sensor step, except `hit-calm`.
- **XF-43** In forest/overcast, YOLOX reported 5211 unmatched boxes and
  matched the balloon in none of the 292 fully visible frames (SIM-F62).
  The flight returned and landed without a commit. Landing and replay made
  the default loop command exit successfully, but two mission checks failed.
  Treat an unscored pass as unknown. None of these scenes is held out.
- **XF-44** YOLOX passed both rendered field scenes but failed forest/overcast
  and warehouse/indoor_dim (SIM-F62, SIM-F63). The warehouse flight missed
  most fully visible frames despite only three unmatched boxes. A low count
  of unmatched boxes alone cannot establish coverage. The low-sun forest
  case with YOLOX was skipped. No acceptance conclusion follows.
- **XF-45** The first sweep's legacy case digest differs between the Mac and
  one Linux x86-64 host (SIM-F64). The same seed and plan ID gave small
  differences in ten floating-point values. The source remains open.
