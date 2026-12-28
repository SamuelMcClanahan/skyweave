# Isaac Sim handoff: first run on a GPU machine

Written 2026-12-27 for the agent that works on the rented GPU instance. It
says where things stand and where to look. It decides nothing: decisions are
the `SIM-D` rows in `DRONE_CONTRACTS_D0.md` section 11.7.

## The task

Bring up the simulator in Isaac Sim 6.3 for the first time. Follow "GPU day"
in `v2/src/skyweave2/drone/fullsim/README.md`, steps 0 to 3, in order:

| Step | What it settles |
| --- | --- |
| 0. Machine | GPU, driver and container start; Isaac Sim's Python imports numpy and PyYAML |
| 1. Plant A/B check | PhysX moves the vehicle as the no-GPU reference plant does; run twice, same digits |
| 2. Pictures | The camera sees the balloon where the lens model puts it; the light level is set |
| 3. Flight check | ArduCopter 4.7.0 SITL flies the vehicle, on the reference plant first, then in PhysX |

Done means: each step passes, or its failure is written down with the output.
Each point marked `UNVERIFIED` in `isaac_plant.py` and `isaac_world.py` is
settled by one of these steps. Record results as new `SIM-F` rows.

## State

Never run, by anyone: every line that calls Isaac Sim, any render, and any
flight of `cone_x_tmotor`. The Isaac calls were written from the v6.3.0
source. Expect some to be wrong.

Run on a Mac with no NVIDIA GPU: the fast tests, on the reference plant; the
lines that write the USD stage, on a plain USD stage.

| Part | File in `v2/src/skyweave2/drone/fullsim/` |
| --- | --- |
| Commands | `__main__.py` |
| Vehicle, balloon and camera in Isaac Sim | `isaac_plant.py`, `isaac_world.py` |
| Scenes (13, plain shapes) | `scenes.py`, `scene_usd.py` |
| World loop, truth boxes, sensor step | `world.py`, `sensor.py` |
| Force model and the no-GPU plant | `forces.py`, `rigid_body.py` |
| ArduPilot lock step | `bridge.py`, `json_backend.py` |
| Vehicle to use | `vehicles/cone_x_tmotor.yaml` (0.734 kg) |

## Read first

1. `CLAUDE.md`: the standing rules.
2. `fullsim/README.md`: how the parts fit, the clauses, "GPU day", known gaps (`XF-`).
3. `DRONE_CONTRACTS_D0.md` section 11.7: SIM-D10 and SIM-D13 to SIM-D19 (decisions);
   SIM-F29 and SIM-F34 to SIM-F38 (what the code rests on).
4. `ISAAC_SIM_SETUP_PLAN.md`: the longer plan. A proposal; it sanctions no work.

## Traps

- `SimulationApp.close()` ends the process at once. Print before it and pass
  the status as `exit_code` (SIM-F38; `__main__._run` does this).
- Two Pythons: Isaac Sim's own 3.12 in the container for the plant and the
  pictures; this repo's 3.10 on the host for SITL and `check`.
- The light level per lux is a guess. The first pictures set
  `INTENSITY_PER_LUX` in `scene_usd.py`.
- Tests that were failing before this work, on the Mac:
  `test_r3_vd9_recording_made_before_dw_replays_to_its_own_track_records`;
  `test_s11_s12_gate_worlds_and_e1_camera_output_are_unchanged` (depends on the
  CPU, E1-F34); and a few timing tests in `test_d_percepd.py` and
  `test_u_ground_ui.py` that change from run to run. Do not edit them to pass.

## Limits

- Every number in the vehicle file is Provisional. Never write "Measured".
- Gate scenes, goldens and `v1/` do not change. The SITL frame file
  `harness/frames/cone_x.json` stays at 0.64 kg until a new hover check (SIM-D18).
- None of the 13 scenes is held out yet, so no result on them is an acceptance result.
- The repository is public. No key, token, host address or log with one goes in.
- Samuel accepted NVIDIA's licence (SIM-D19). Accounts, log-ins and payment are his.

## Waiting on Samuel

The Onshape assembly (centre of mass, drag areas), the held-out scenes, the
detector's licence, and decisions on clauses [X1] to [X11]. None of them
blocks steps 0 to 3.

## Not built

Pictures into `percepd`, the detector, the closed loop with the intercept
code, and the sweep runner. They come after steps 1 to 3.
