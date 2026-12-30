# Isaac Sim handoff

Written 2026-12-27, brought up to date on 2026-12-28 after the first run on a
GPU machine and the first two closed-loop sweeps, and on 2026-12-29 after the
work of SIM-D22 and of SIM-D23. It says where things stand and where to look. It decides nothing:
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
| 4b. Camera grid | 6 frame rates by 6 latencies, 111 runs. The pass works at 200 ms and less from 2 frames a second and at 400 ms from 5; later than that the commit comes after the vehicle has passed the balloon; at 1 frame a second no track is confirmed | SIM-F49, SIM-F50 |

Built on 2026-12-29 (SIM-D22) and flown the same day on the rented machine:

| Part | Result | Finding |
| --- | --- | --- |
| `loop --external` and `docker/isaac/loop.sh` | The closed loop in PhysX: the touch pass (S2, seed 1) lands and passes, miss 0.057 m (0.060 m on the reference plant). A second flight gives the same digits | SIM-F52 |
| `percepd-check` (clause [X13]) | The pictures through `percepd` to [P1] packets, with a stand-in detector for the red balloon. All 13 scenes pass on rendered pictures; a low sun gives the largest box error | SIM-F52 |
| `pass.json` | The place of the vehicle at the commit and the closest approach of the whole approach, for each run and in the sweep's table | SIM-F50, XF-29 |
| Sweep `camera_edge`, 250 runs | The commit comes before the balloon while the latency plus one frame period stays under about 600 ms. Past that the vehicle reaches the balloon before the commit (108 flights) | SIM-F53 |
| Sweep `wind`, 125 runs | A wind from ahead loses the lock: 1, 4 and 5 of 5 flights fail at 3, 4 and 5 m/s. From the side and behind all pass. The forward camera looks down as the vehicle leans | SIM-F54 |
| Sweep `camera_jitter`, 65 runs | A mean latency jitter of 100 ms already loses the lock in most flights at 30 frames a second; 300 ms fails 4 of 5 | SIM-F55 |

Built on 2026-12-29 for the goal of SIM-D23 (one end-to-end hit with the detector
and the errors in it), and flown on Samuel's Mac in the SITL container
(`v2/docker/sitl/run.sh`; it works there, about 25 s for a box-camera flight):

| Part | Result | Finding |
| --- | --- | --- |
| `loop --pictures painted` ([X14]) | The detector in the loop: painted pictures through `percepd` into the companion core, with a stand-in detector for red regions. First flight: a hit at 0.066 m, the balloon found in every frame where it is wholly in view | SIM-F56 |
| `hit.json` | Did the vehicle's reference point enter the balloon's sphere, and was that after the commit | SIM-F56, XF-38 |
| `--sitl-param`, `sitl:` grid names, `loop --fault` ([X15]) | ArduPilot's own sensor errors at launch, and faults that start in flight | SIM-F56, XF-39 |
| `readiness` ([X16]) and `configs/fullsim_readiness_e1_touch.yaml` | 23 suites, 73 flights, 40 minutes on the Mac. `ready_in_sim` is false: 10 of 12 judged suites pass; bad frames lose 1 of 5 and the decoys fail with the stand-in detector | SIM-F57 |
| `serve --pictures`, `loop --external --pictures rendered` ([X18]) | The picture service ran with both makers. The Isaac results below use the in-process companion core | SIM-F56, SIM-F60, XF-41 |
| `loop --pictures painted --detector onnx` | percepd's ONNX detector (YOLOX-Tiny) in the loop, one flight: a hit at 0.09 m, the balloon found in 98 % of the frames | SIM-F58 |
| The process rehearsal ([X17]) | Built in `0d2ff20`. Runs the real companion process on the host clock with a separate camera process and painted pictures | SIM-F56 (7), XF-40 |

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
4. Built and flown 2026-12-29: the loop in PhysX and pictures into `percepd` (the
   table above; "GPU day" step 4 in the README). The detector now runs in the loop on painted and rendered pictures.
   The up-looking pass of E2b is still outside the approved scope.
5. From the first sweep: the camera timing measured on the Cubie's CPU never gets a
   lock (XF-23), and a 5 m/s wind loses it on one seed (XF-24). Samuel has not yet
   confirmed the sweep's ranges (`v2/configs/fullsim_sweep_first.yaml`).
6. From the camera grid (SIM-F49, XF-28): the detector on the vehicle has to give
   about 3 to 5 pictures a second with no more than 200 to 400 ms from picture to
   box for this pass. The Cubie's CPU gives 0.7 a second at 1334 ms. A run's `passed`
   does not check the miss: read `no_crossing` in the sweep's summary (XF-27).
7. From SIM-F50 (XF-29): with a latency between 400 and 700 ms and more, the vehicle
   reaches the balloon during the pursuit, before the commit, because guidance uses an
   old picture's range as if it were of now. Whether guidance should correct for the
   vehicle's own motion since the capture is Samuel's decision. Nothing is built for it.
8. Open after the flights of 2026-12-29: why latency jitter loses the lock (XF-33);
   the wind from ahead with a camera fixed to the body (XF-34).

9. From the readiness run (SIM-F57): the two failing suites (one bad-frames flight
   that never commits, read in SIM-F57 (3); the decoys with the stand-in detector,
   XF-36) and the barometer step that moves the pass by 0.8 m (XF-39, no cause
   yet). The poor sensor set is answered: the FC refused it on the ground, and with
   the values written in the air 3 of 3 flights hit (SIM-F59).
10. [X18] On the rented machine, both detectors ran on Isaac renders in PhysX
    (SIM-F60). On field/overcast, the red detector reported 701 unmatched boxes
    and YOLOX reported none. In forest/overcast YOLOX missed all 292 fully visible
    frames. That flight landed and replayed but failed its scorecard (SIM-F62).
    YOLOX also failed in the dim warehouse and passed the low-sun field.
    The low-sun forest run with YOLOX was skipped at the rental cutoff
    (SIM-F63). All nine completed flights, including a diagnostic repeat,
    landed and replayed. Seven scorecards passed. These are probe results.
11. [X17] The process rehearsal and [X18] exercise different parts of the stack.
    Neither run establishes the timing of the deployed board and camera together.
    The readiness verdict in SIM-F57 remains false.
12. The Linux fast tier exposed a legacy case digest difference also present
    on the merged baseline (SIM-F64, XF-45). Preserve the existing fixture
    while investigating how the two platforms generate the seeded cases.

| Part | File in `v2/src/skyweave2/drone/fullsim/` |
| --- | --- |
| Commands | `__main__.py` |
| Vehicle, balloon and camera in Isaac Sim | `isaac_plant.py`, `isaac_world.py` |
| Scenes (13, plain shapes or NVIDIA's models) | `scenes.py`, `scene_usd.py` |
| World loop, truth boxes, sensor step | `world.py`, `sensor.py` |
| Force model and the no-GPU plant | `forces.py`, `rigid_body.py` |
| ArduPilot lock step | `bridge.py`, `json_backend.py` |
| Closed loop on the simulator, sweep over assumptions | `loop.py`, `variation.py`, `sweep.py` |
| Pictures through `percepd` | `percepd_feed.py` |
| The detector in the loop, painted and rendered | `picture_camera.py`, `picture_painter.py`, `picture_service.py` |
| Timed faults | `faults.py` |
| The readiness run | `readiness.py`, plan in `v2/configs/fullsim_readiness_e1_touch.yaml` |

## Read first

1. `CLAUDE.md`: the standing rules.
2. `fullsim/README.md`: how the parts fit, the clauses, "GPU day", known gaps (`XF-`).
3. `DRONE_CONTRACTS_D0.md` section 11.7: SIM-D10 and SIM-D13 to SIM-D19 (decisions);
   SIM-F29 and SIM-F34 to SIM-F58 (what the code rests on, and the runs); SIM-D20 to
   SIM-D23.
4. `ISAAC_SIM_SETUP_PLAN.md`: the longer plan. A proposal; it sanctions no work.

## Traps

- `SimulationApp.close()` ends the process at once. Print before it and pass
  the status as `exit_code` (SIM-F38; `__main__._run` does this).
- Two Pythons: Isaac Sim's own 3.12 in the container for the plant and the
  pictures; this repo's 3.10 on the host for SITL and `check`.
- Run one Isaac Sim at a time (SIM-F42). The SITL tests take instance 0 too, so do not
  run them next to `fly.sh`.
- NVIDIA's models never go into this public repository: their licence bars it (SIM-F44).
- The drone fast tier has a time budget of 30 s that is itself a test
  (TESTING_DOCTRINE rule 6). It is near it: keep new fast tests small.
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
detector's licence, decisions on clauses [X1] to [X18], the ranges of the first sweep and
the values of the three new plans, what to do about the late commit of SIM-F50,
the jitter of SIM-F55 and the headwind of SIM-F54, the suites and limits of the
readiness plan (SIM-F57).
