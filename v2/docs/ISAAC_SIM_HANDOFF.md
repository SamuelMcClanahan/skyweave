# Isaac Sim handoff

Written 2026-12-27, brought up to date on 2026-12-28 after the first run on a
GPU machine and the first two closed-loop sweeps. It says where things stand and where to look. It decides nothing:
decisions are the `SIM-D` rows in `DRONE_CONTRACTS_D0.md` section 11.7.

## State

Steps 0 to 3 of "GPU day" in `v2/src/skyweave2/drone/fullsim/README.md` have run
on a rented L40S (Brev, VM mode):

| Step | Result | Finding |
| --- | --- | --- |
| 0. Machine | Works. Scripts in `v2/docker/isaac/` | SIM-F40 |
| 1. Plant A/B check | Passes, same digits each time | SIM-F41 |
| 2. Pictures | 11 of 13 scenes pass; the two with a low sun fail in the check, not the camera (XF-17) | SIM-F42, SIM-F43 |
| 2b. Real trees | NVIDIA's models with `--assets` | SIM-F44 |
| 3. Flight check | ArduCopter flies in PhysX as on the reference plant. `cone_x_tmotor` oscillated on both until it got the real FC's gyro filter | SIM-F45 to SIM-F47 |
| 4. Closed loop and sweep | The E1 touch pass flies on the reference plant (no GPU). First sweep: 96 runs, 73 pass; the slow camera timing and a 5 m/s wind are what fail | SIM-D21, SIM-F48 |
| 4b. Camera grid | 6 frame rates by 6 latencies, 111 runs. The pass works at 200 ms and less from 2 frames a second and at 400 ms from 5; later than that it ends short of the balloon; at 1 frame a second no track is confirmed | SIM-F49 |

To set up a new machine, from a clone: `v2/docker/isaac/setup-host.sh`,
`setup-sitl.sh`, then `fetch-assets.sh` for the trees.

## Next

1. Done 2026-12-28: `cone_x_tmotor` flies the real FC baseline's control entries
   and passes the flight check on both plants (SIM-F46, SIM-F47).
2. Noise and blur by light level, so that dim scenes differ from bright ones (XF-14).
   It needs a bench record of the camera's noise against gain.
3. Done 2026-12-28: the closed loop with the intercept code and the sweep runner
   (`loop.py`, `sweep.py`, clause [X12], SIM-F48). They use the harness's camera boxes
   on the reference plant.
4. The parts not built: pictures into `percepd`, the detector, the loop in PhysX, and
   the up-looking pass of E2b (not sanctioned yet).
5. From the first sweep: the camera timing measured on the Cubie's CPU never gets a
   lock (XF-23), and a 5 m/s wind loses it on one seed (XF-24). Samuel has not yet
   confirmed the sweep's ranges (`v2/configs/fullsim_sweep_first.yaml`).
6. From the camera grid (SIM-F49, XF-28): the detector on the vehicle has to give
   about 3 to 5 pictures a second with no more than 200 to 400 ms from picture to
   box for this pass. The Cubie's CPU gives 0.7 a second at 1334 ms. A run's `passed`
   does not check the miss: read `no_crossing` in the sweep's summary (XF-27).

| Part | File in `v2/src/skyweave2/drone/fullsim/` |
| --- | --- |
| Commands | `__main__.py` |
| Vehicle, balloon and camera in Isaac Sim | `isaac_plant.py`, `isaac_world.py` |
| Scenes (13, plain shapes or NVIDIA's models) | `scenes.py`, `scene_usd.py` |
| World loop, truth boxes, sensor step | `world.py`, `sensor.py` |
| Force model and the no-GPU plant | `forces.py`, `rigid_body.py` |
| ArduPilot lock step | `bridge.py`, `json_backend.py` |
| Closed loop on the simulator, sweep over assumptions | `loop.py`, `sweep.py` |

## Read first

1. `CLAUDE.md`: the standing rules.
2. `fullsim/README.md`: how the parts fit, the clauses, "GPU day", known gaps (`XF-`).
3. `DRONE_CONTRACTS_D0.md` section 11.7: SIM-D10 and SIM-D13 to SIM-D19 (decisions);
   SIM-F29 and SIM-F34 to SIM-F49 (what the code rests on, and the runs); SIM-D20 and
   SIM-D21.
4. `ISAAC_SIM_SETUP_PLAN.md`: the longer plan. A proposal; it sanctions no work.

## Traps

- `SimulationApp.close()` ends the process at once. Print before it and pass
  the status as `exit_code` (SIM-F38; `__main__._run` does this).
- Two Pythons: Isaac Sim's own 3.12 in the container for the plant and the
  pictures; this repo's 3.10 on the host for SITL and `check`.
- Run one Isaac Sim at a time (SIM-F42). The SITL tests take instance 0 too, so do not
  run them next to `fly.sh`.
- NVIDIA's models never go into this public repository: their licence bars it (SIM-F44).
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
detector's licence, and decisions on clauses [X1] to [X12], and the ranges of the first sweep.
