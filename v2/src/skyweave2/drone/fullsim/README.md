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
      |                    - isaac_plant.IsaacPlant      PhysX (NOT RUN yet)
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
  `Measured` value without `evidence`. `model_id()` is the SHA-256 of the
  schema, the name and the values.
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
  Parameters reach SITL through the launch defaults file only ([F1]).
- **[X7] Plant A/B check.** `plant_check.py`: the same open-loop motor
  scripts run on the reference plant and on the plant under test, and the
  motion must agree inside `LIMITS`.

## Commands

From `v2/`, on Linux x86-64 (the pinned SITL binary needs it):

```bash
# the scripted flight on the reference plant (about 40 s)
uv run python -m skyweave2.drone.fullsim check --seed 1

# with wind: air that moves east at 4 m/s, gusts of 1 m/s, no landing (XF-8)
uv run python -m skyweave2.drone.fullsim check --seed 1 --wind-ned 0 4 0 --gust-sigma 1 --no-land

# tests
uv run pytest tests/drone/test_x_fullsim.py            # fast
uv run pytest tests/drone/test_x_fullsim_sitl.py       # slow, needs SITL
```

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

Needed (Isaac Sim 6.3 requirements page, read 2026-12-18): Linux x86-64,
NVIDIA RTX GPU with 16 GB VRAM or more, 32 GB RAM, Isaac Sim 6.3 in its own
Python 3.12 environment. This repo is pinned to Python 3.10, so two
environments run side by side: Isaac Sim's for the bridge and the plant,
this repo's for SITL and the pilot script. The Isaac side imports this
package from source and needs only numpy and PyYAML.

`isaac_plant.py` has never run. Do the steps in order; each one isolates
one kind of fault.

1. **Plant A/B check.** In Isaac Sim's Python, with `PYTHONPATH=v2/src`:

   ```bash
   python -m skyweave2.drone.fullsim plant-check --plant isaac --seed 1
   ```

   It prints one table: 4 scripts (climb, yaw, pitch, roll) by 4 quantities.
   All rows must say PASS. How to read a failure:

   | Symptom | Likely cause in `isaac_plant.py` |
   | --- | --- |
   | Import or attribute error | an API name differs in the installed version |
   | `climb` position wrong by a constant factor | the step is not `1 / physics_hz`, or the force lasts more than one step |
   | `yaw` rate wrong by 57.3 | angular velocity is in deg/s |
   | `pitch` and `roll` swapped or sign-flipped | quaternion order, or a frame conversion |
   | Slow loss of rotation rate | PhysX damping is still on |

2. **Flight check.** Terminal 1 (Isaac Sim's Python): `python -m
   skyweave2.drone.fullsim serve --plant isaac --seed 1`. Terminal 2 (this
   repo): `uv run python -m skyweave2.drone.fullsim check --external --seed 1
   --speedup 1`. Compare the report with the reference-plant report above.
3. **Camera.** `IsaacCamera` in `isaac_plant.py` is a sketch from the
   migration guide. Render one frame, check its size and the view direction
   (the `cone_up` mount looks up), then feed frames to `percepd`.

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
- **XF-5** The closed-loop harness (`harness/sitl_loop.py`, camera, tracker,
  companion core) does not fly this simulator yet. Its worlds name an
  airframe by contract [S12]; adding a JSON airframe is a contract decision.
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
- **XF-7** Isaac Sim 6.x deprecated `isaacsim.core.api` (`World`). The
  adapter uses the Core Experimental API. Several of its calls could not be
  confirmed in the docs (marked `UNVERIFIED` in the file).
