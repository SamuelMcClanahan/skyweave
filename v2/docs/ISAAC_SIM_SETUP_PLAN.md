# Isaac Sim setup plan (proposed)

Status: a proposal, written on 2026-12-21. It is not a phase brief and it
sanctions no work. Samuel decides what becomes a phase.

Labels: nothing here is Measured. Web facts were read on 2026-12-21 by a
research agent; the requirements page and the Pegasus page were read a
second time and agree. Nothing was run on an NVIDIA machine. The camera
and timing numbers are the bench records of 2026-12-21 (SIM-F23 to
SIM-F26). Every vehicle number is Provisional.

## 1. What is decided

| Point | Decision | Row |
| --- | --- | --- |
| Who owns the physics | Isaac Sim (PhysX): integration, contact, the targets | Samuel's brief, 2026-12-21 |
| Flight controller in the loop | ArduCopter 4.7.0 SITL, unchanged, and MAVLink to our own companion code, unchanged | the brief; [F1] |
| Camera | The real lens: `cal_20261221`, 1379.2 px, 70 degrees across | SIM-D13, SIM-F24 |
| Detector | Public models and data for now | SIM-D14 |
| Scenes | A field, a forest, a very large indoor warehouse; light from dim indoor lamps to a bright sky | SIM-D19 |
| Licence | Samuel accepts NVIDIA's licence for Isaac Sim | SIM-D19 |
| Drag | Estimated from the CAD shape | SIM-D15 |
| Propeller and motor | T-Motor's table, the T5143S rows | SIM-D15, SIM-D17, SIM-F30 |
| GPS noise | A guess | SIM-D15 |
| Mass | 0.734 kg until the vehicle is weighed: V-F6's 0.64 kg plus about 94 g of bolts, wire and the Cubie | SIM-D17, SIM-D18, SIM-F32 |
| Centre of mass | From CAD until the vehicle is assembled | SIM-D2 |
| Battery resistance | Assumed | SIM-D3 |
| The machine | Samuel finds one later | SIM-D15 |

## 2. The machine

Isaac Sim 6.3 (documentation dated 2026-12-18).

| | Minimum | Good |
| --- | --- | --- |
| System | Ubuntu 24.04 or 26.04, or Windows 11. No macOS | the same |
| GPU | GeForce RTX 4080, 16 GB | RTX 5080, 16 GB |
| Memory | 32 GB | 64 GB |
| Disk | 50 GB SSD | 500 GB SSD |
| Driver | Linux 595.58.03, Windows 595.97 | the same |

A GPU without RT cores (A100, H100) is not supported. The container
image is for Linux only.

Ways to get one: an own Linux PC with an RTX 4080 or 5080 (about 2,000 to
3,000 dollars, from memory), or a rented cloud GPU. Work headless over SSH
and look at recorded video. A streaming client for the Mac exists; its
page says it works best on a local network.

### Cloud options (SIM-F33)

Read on the web on 2026-12-21 by a research agent. Prices are US dollars
for one hour; most came from a price tracker, not from the provider's
console. Nothing was rented, so nothing here was tried.

| Option | GPU | Price | Isaac Sim on it | Friction |
| --- | --- | --- | --- | --- |
| AWS g6.4xlarge | L4, 24 GB; 16 vCPU, 64 GB | 1.32; spot about 1.07 | Reported: AWS tested Isaac Sim 6.2 on L4. 6.3 not confirmed | A new account has a GPU quota of 0 and must ask for it; the wait is not published |
| AWS g6e.2xlarge | L40S, 48 GB; 8 vCPU, 64 GB | 2.24; spot about 1.93 | Official: NVIDIA's 6.3 guide for AWS names it | The same quota |
| NVIDIA Brev, 1x L40S | L40S, 48 GB | not read (the price page gave nothing) | Official: NVIDIA's 6.3 guide for Brev uses it, in VM mode | No quota request; prepaid credits |
| Google Cloud g2-standard-16 | L4, 24 GB; 16 vCPU, 64 GB | 1.15; spot 0.69 | Reported | Billing upgrade, then two quota requests; forums report refusals |
| Hyperstack RTX A6000 | A6000, 48 GB | 0.50; spot 0.40 | Not known: no report found | Prepaid; a real VM |
| Hetzner GEX45, by the month | RTX PRO 4000 Blackwell, 24 GB | 214 euros a month and 209 euros once | Likely, not confirmed | An order; Finland |
| RunPod pods, Vast.ai containers | RTX 4090 and others | 0.3 to 0.9 | Not for this: a container with the host's driver; the RTX renderer and the streaming ports are not confirmed | Low |

Recommendation of the research: AWS first (g6.4xlarge for daily work,
g6e.2xlarge if the L4 does not do), because it is a real VM with an
NVIDIA guide and a ready image, the disk stays when the machine is
stopped (about 16 dollars a month for 200 GB), and the streaming ports
can be opened. Brev is the fallback if the quota request is slow. For a
large batch, Google Cloud spot is the cheapest option with a report that
it works.

Rough month: 40 hours of work and a 200 GB disk is about 70 dollars on
the AWS L4 machine and about 105 on the L40S. A batch of 300 GPU-hours
adds about 320 dollars on AWS spot or about 205 on Google Cloud spot. A
PC of one's own pays back after about 2,000 rented hours.

Not verified: the quota wait for a new account; Isaac Sim 6.3 on an L4;
the spot prices; whether the machine's CPU keeps the 1200 Hz lock step
with SITL at a useful speed; Brev's price.

Isaac Sim wants Python 3.12 (from the simulator branch's README, not
checked again). This repository pins 3.10. Two environments, then: the
simulator in one, our drone code in the other, with sockets between them.

## 3. The loop

One physics step at a time, in lock step:

1. Isaac Sim steps PhysX at 1200 Hz.
2. A callback in that step computes the air forces (section 4) and puts
   them on the vehicle body. PhysX has no aerodynamics; every Isaac drone
   stack computes them in code.
3. The bridge answers ArduPilot's JSON backend: time, gyro, body
   acceleration, position, velocity, attitude.
4. ArduCopter SITL makes its own barometer, GPS and compass readings from
   that, with their errors (`SIM_*` parameters), and runs the real flight
   code.
5. SITL's serial port speaks MAVLink to our `fc_link`, companion core,
   tracker and guidance. No change to them.
6. The camera renders every 15th physics step (80 pictures per second).
   The pictures go to the detector, the detections to the companion.

Slow rendering makes a run slow. It does not change the run.

### What exists

Branch `claude/charming-gauss-4w0sni` (one commit, 484d8a0, not merged,
no decision rows) holds `v2/src/skyweave2/drone/fullsim/`:

- Real code: the force model (battery sag, motor lag, thrust and torque
  from a table, a linear inflow loss, rotor drag, body drag by axis at a
  centre of pressure, gyroscopic torque, seeded gusts); the lock step with
  SITL; the frame conversions; a vehicle file with a label on each value;
  a flight check; a plant that needs no GPU, on which the flight check
  ran.
- A stub: `isaac_plant.py`. It never ran. Its quaternion order, its
  angular-velocity units, the life of an applied force and the step
  length are marked unverified. Its camera has no distortion, no exposure
  and no timing.
- Not there: targets and scenes, the perception loop on this simulator,
  the delay layer, a sweep runner, a tool that fits the model to a flight
  log, ground effect, wind that changes with position.

The vehicle file's numbers are placeholders.

### Recommendation

Extend that branch. Move its force model into Isaac's physics callback, so
that PhysX integrates and owns contact. Keep the no-GPU plant as the
thing to compare against in tests.

| Other way | Why not |
| --- | --- |
| Pegasus Simulator | Its newest release is for Isaac Sim 5.1. Its ArduPilot interface is experimental and "was not tested in this version". It is made for PX4 |
| Isaac Lab | Thousands of vehicles on the GPU, but no SITL: it cannot test the real flight code. Useful later for a model-predictive or learned controller |

## 4. The vehicle model

| Term | Numbers it needs | Where they come from now | Better later |
| --- | --- | --- | --- |
| Thrust against motor speed | one coefficient | T-Motor's table, the T5143S rows: 1.404e-6 N s^2/rad^2 (SIM-F30) | bench runs with RPM |
| Torque against motor speed | one coefficient | 0.012 m times the thrust, from published thrust-stand tests of the T-Motor 5143 (SIM-F34) | bench runs |
| Thrust loss with air speed through the rotor | a curve against advance ratio | published curves for like 5 inch propellers, as a straight line (SIM-F34) | flight logs |
| Rotor side force, blade flapping | two coefficients | a published rotor-drag value from a 0.61 kg quad (SIM-F34) | flight logs |
| Descent through the own wash | a correction | published | - |
| Body drag by direction (the tall cone: much more from the side) | drag area on three axes | CAD shape | flight coast-downs |
| Moment of the drag (it acts above the centre of mass) | the centre of pressure | CAD shape | flight logs |
| Motor and ESC lag, ESC delay | two time constants, one delay | a published 39 ms from another 5 inch quad (SIM-F34) | the RPM step runs |
| Battery sag | voltage curve, resistance | assumed (SIM-D3) | flight logs |
| Ground effect | rotor radius, height | a published formula | - |
| Wind, shear, turbulence | mean, spread and length for each axis | assumed | an anemometer at the site |
| Mass, centre of mass, inertia | - | CAD | scale and swing tests |

The drone and the target must feel the same wind field.

## 5. Camera and perception

The simulated camera:

- Lens: `cal_20261221` and its distortion, in Isaac's OpenCV pinhole
  lens model. Check: render the ChArUco target in the simulator, run the
  same calibration, get the focal length back within about 1 px.
- Exposure: about 9 ms indoors (SIM-F26); daylight is shorter and not
  known. Motion blur is off by default in the renderer; if it is needed,
  average several renders over the exposure.
- A step of our own after the render: gain, noise of about 3 counts of
  255, black cut at 0, an auto-exposure rule.
- Frame times: 12 ms for 87 % of the frames, 16 ms for 13 % (SIM-F25).
- Time stamps as the real ones lie (SIM-F26): the middle of the exposure
  is 7.5 ms before the driver's stamp; `t_cap` is 20 ms after the middle
  with no load and about 70 ms with the detector's load.

The Cubie is not in the loop. The detector runs on the simulation
machine, behind percepd's own backend interface, and each result gets a
delay drawn in simulator time.

Two perception modules, to swap:

- "truth": the true box with noise, drop-outs and false boxes, as the
  harness's camera does today. For sweeps: fast, no rendering.
- "rendered": the rendered picture through a real detector. For checks
  of realism.

Public models to start with: COCO `yolox_tiny` (the board runs it; it has
sports ball, kite, frisbee and airplane, no balloon). Open Images V7 has a
balloon class, and a small YOLOv8 trained on it is public (its licence is
AGPL-3.0, from memory; YOLOX is Apache-2.0). An open-vocabulary detector
can find "balloon" from the word alone and can label data. Later, the
simulator's own annotators give labelled pictures for a model of our own.

## 6. Delays and errors to put in

Each is a named value with its own seeded random stream.

| Name | First value |
| --- | --- |
| exposure length | 9 ms indoors; daylight not known |
| middle of exposure to driver stamp | -7.5 ms, spread 1.5 ms |
| frame interval | 12.0 ms (87 %), 16.1 ms (13 %) |
| `t_cap` after the middle of exposure | 20 ms; under load, median 70 ms (18 to 220) |
| detector time | cool about 0.3 s; hot: median 1.37 s, 10 % below 1.27, 90 % below 1.62 |
| detector output rate | 0.7 per second hot; higher when cooled, not known |
| detector error | centre and size noise, drop-outs, false boxes (the harness's values) |
| percepd to companion | about 1 ms, assumed |
| attitude age | 0 to 100 ms, assumed (the link check is not done) |
| MAVLink transport | delay, loss, wrong order, a gap |
| ESC delay, motor lag | 0 and 0.03 s, a guess |
| IMU, barometer, compass noise and bias | SITL's values, then the static log |
| GPS error | a guess |
| camera mount angle | a few degrees, not measured |
| clock offset, FC to companion | assumed |
| wind and gusts | assumed |

## 7. Targets and scenes

The balloon: a sphere about 0.28 m across; lift of about 0.1 N with
helium, or a little weight with air; drag coefficient about 0.47; added
mass of half the air it displaces, as a force of our own (PhysX has
none); free in the wind, or on a tether of short jointed pieces. Near the
vehicle the rotor wash moves it (about 7 m/s under the rotors at hover,
an estimate): model that, or the last metre is wrong.

Other targets later: a paper plane as a glider with lift, a kite. Things
that are not targets: a bird, a person.

Scenes (SIM-D19): a field, a forest and a very large indoor warehouse,
with light from dim indoor lamps to a bright sky. Built as plain shapes
with 8 lights, 13 scenes in all (SIM-F35). Sky pictures, textures and
clutter come later; without them a detector sees too little variety.

## 8. Sweeps without overfitting

- One run is fixed by: the scene, the vehicle file, the delay and error
  values, the seed. Its ID is the SHA-256 of those, the model and the git
  revision.
- The parts to swap sit behind interfaces that the code already has:
  the picture source and the detector backend (percepd), the tracker, the
  guidance law, the target's path, the plant, the force model. A
  model-predictive controller is a guidance law that gives setpoints.
- Climbing follows `CAMPAIGN_PROTOCOL.md`: a list of the knobs that may
  move, and a ledger.
- Climb on randomized scenes only. Keep other scene families and seeds
  held out, and never tune on them (the gate-scene rule). Report the
  held-out score and its spread, not the best seed.
- Each run logs: the truth at 100 Hz, frame stamps, detections, tracker
  state, setpoints, the MAVLink log, every random draw, and a score:
  touched or not, miss distance, time to contact, how long the track
  held, energy.

## 9. Bending of the frame

Not at first for the arms: their first bending mode is likely far above
what the controller reacts to. The tower is the exception: the camera is
at its tip, so its sway moves the aim. A model for it: a two-axis joint
at the tower's base with a spring and a damper, set from a measured first
mode (a tap test filmed at 80 pictures per second, or the FC's fast IMU
log).

Data needed: a 3D assembly with each part as its own body, the material
of each part (the laminate's stiffness and density, the tower's print
material and wall), and each part's mass and place. Today the repository
side has only 2D plate drawings.

## 10. Stages

| Stage | Gives | Check |
| --- | --- | --- |
| 0 | The machine, Isaac Sim 6.3, the driver | The branch's plant check against the no-GPU plant passes; the stub's unverified points are settled |
| 1 | The force model in Isaac's physics step; a SITL flight | The flight check agrees with the no-GPU plant; a run repeats exactly |
| 2 | The vehicle model of section 4, with the T-Motor table and the CAD drag | A test for each term; hover throttle against the first flight log, when there is one |
| 3 | The camera of section 5 with its time stamps | The simulated calibration gives the lens back; a simulated LED test gives the stamp offsets back |
| 4 | Balloon scenes; both perception modules; our harness on this simulator | Closed-loop runs; "truth" against "rendered" compared |
| 5 | The sweep runner, randomized scenes, labelled pictures; Isaac Lab if wanted | The ledger; the held-out score |

## 11. What needs no NVIDIA machine

State on 2026-12-21 (SIM-D16, SIM-D19, SIM-F30, SIM-F31, SIM-F34 to SIM-F36):

| Part | State |
| --- | --- |
| The camera's time stamps and the detector's delay, in the existing harness | Done, off by default: `CameraSimConfig.stamp_*`, `with_bench_timing(..., "cubie_cpu_hot")` |
| The balloon's motion | Done as a target kind: `targets.FreeBalloon` (drift and rise; no gusts, no rotor wash) |
| T-Motor's table | Saved: `v2/configs/tmotor_v2207_v2_kv1750_6s.csv`; the thrust coefficient is in SIM-F30 |
| The simulator's code | In the working tree: `v2/src/skyweave2/drone/fullsim/` (the 16 files of the simulator branch and the new ones). Not committed |
| The vehicle file with the working mass, T-Motor's rows and published propeller data | Done: `fullsim/vehicles/cone_x_tmotor.yaml` (SIM-F34). Runs open loop on the reference plant; has not flown with ArduCopter. Drag and centre of mass wait for the CAD assembly |
| Scenes | Done as plain shapes: 3 places, 8 lights, 13 scenes (SIM-F35). Written to a USD stage on the Mac; not rendered |
| The world loop: vehicle, balloon, camera frames at 80 per second, truth boxes, sensor step | Done on the reference plant (`fullsim/world.py`), with the lens measured on 2026-12-21 |
| The Isaac Sim side: plant, balloon body, camera, scene, the smoke run | Written from the v6.3.0 source; never run (SIM-F36). First run: the README's "GPU day", steps 0 to 3 |
| The age of the attitude on the MAVLink path | Waits: it needs SITL (Linux x86-64) to test |
| A closed-loop run with the recorded timing | Waits: it needs SITL |
| A trial of the public detectors on real pictures | Waits: a ball or a balloon in front of the camera at known distances |
| Which scenes are held out | Samuel's choice |

## 12. Open for Samuel

| Point | Note |
| --- | --- |
| The machine | He sets up a rented instance (SIM-D19). The account, its log-in and the payment are his. Needed from him then: SSH from the Mac to the instance, and a way to bring the uncommitted code there (a push of the branch, or a copy) |
| The CAD assembly | Centre of mass and the drag areas come from it (SIM-D19) |
| The simulator's clauses | The README's [X1] to [X11] are Provisional, and the [S12] question (a JSON airframe in the harness) is open. They need his decisions before a merge |
| The SITL frame file's mass | It still says 0.64 kg. It changes to 0.734 kg (SIM-D18) together with a new hover check in SITL on a Linux machine |
| Which lens the gate worlds and the board use | The simulator uses the measured lens (SIM-D19). The gate worlds keep theirs (E2-D1), and the board's config changes at a bench session |
| The detector's licence | AGPL (the public YOLOv8 with a balloon class) or Apache (YOLOX, no balloon class) |
| Held-out scenes | None of the 13 scenes is held out yet |
| Bending of the tower, a 3D CAD model | In or out |
| Flight logs | Several terms of section 4 can only be found from them |
