# Drone bench runbook (props off)

Date: 2026-11-29. For a local coding agent and Samuel at the bench
together. The agent runs on Samuel's computer and can reach the hardware.
It knows only what is in this repository. This file gives the order and
the rules. The procedures and their pass lines stay in the three deploy
READMEs; this file points to them by section.

## 1. What this is

**Who does what.** Samuel does every physical action: cables, battery,
switches, the button, the ground station. The agent reads, runs the
software checks, runs read-only commands, and records. It proposes each
other command and waits for Samuel's yes (section 2).

**State on 2026-11-29.**

| Item | State |
| --- | --- |
| `main` | The drone stack with the two-stage emergency stop (PR #17) and decisions B-D14 to B-D18, built: `RC_OPTIONS` 8738 (the FC ignores RC overrides, B-D14), `FLTMODE_GCSBLOCK` 16 (MAVLink cannot select GUIDED, B-D15), a Pocket that comes back from a restart with the arm switch high in stage 1 (B-D16), one table of pilot rules (B-D17) |
| Evidence | All from the pinned ArduCopter 4.7.0 SITL and from source reading. **Nothing is Measured** |
| Pocket model file | Never loaded on a radio, never run in EdgeTX Companion (radio README, "Status") |
| The Cubie and the real FC | The Cubie cannot fly the vehicle. With a real FC the setpoint gate stays locked (B-D1): arm, takeoff and velocity setpoints write zero bytes |
| Bench rule | Propellers off |

**Before any file goes on hardware.** `git pull`, then check that the
files are the ones with B-D14 to B-D16, from the repo root:

```bash
grep -n '^RC_OPTIONS,8738$\|^FLTMODE_GCSBLOCK,16$' v2/deploy/fc/skyweave_cone_x.param
grep -n 'stage_1_at_start_with_arm_high\|start_settle_s' v2/deploy/radio/channel_contract.yaml
```

The first command must print two lines and the second two or more. If not,
the files are old ones: tell Samuel and stop. Where a README value differs
from the parameter file, the file and its lint rule hold; record the
difference as a finding.

**IDs for this session.** Findings B-F100 and up, decisions B-D20 and up,
in `v2/docs/DRONE_CONTRACTS_D0.md` section 11.4. The cloud session uses
B-F90 to B-F99 and B-D14 to B-D19.

## 2. Safety rules

1. **Propellers off** for every step, until Samuel says otherwise for a
   named step. Look before each power-up.
2. **No motor power** by default. A battery on the vehicle powers the ESC
   (FC README section 7, step 7). Connect it only on Samuel's yes.
3. **Samuel's yes, in that moment,** for each action that can move a
   motor, writes to the FC, or flashes or changes a device. State the exact
   command first. Examples: flash, load parameters, a calibration, connect
   the battery, start, stop or kill the companion on the Cubie (it sends a
   heartbeat, stream requests and tones to the FC), copy the model to the
   Pocket, run the Cubie install. After the install the companion starts
   by itself at each start of the board (Cubie README section 6).
4. **Without asking:** read files, run the software checks of section 9,
   read logs and status on the Cubie (`systemctl status`, `journalctl`),
   and run the read-only FC read-back (`check_params.py fc`). Tell Samuel
   before the read-back: it takes the FC's USB port.
5. **Stop** at the first step that fails (radio README section 8 says the
   same). Report what you saw. Do not retry with other settings.

**The agent never:**

- starts a motor or a motor test, or sends any command that can;
- arms or force-arms the FC, by MAVLink or any other way;
- writes an FC parameter with any program (pymavlink, MAVProxy, repository
  code). Loading the file is Samuel's step with a ground station (FC
  README section 6);
- sends an RC override or a mode command to the FC;
- adds a parameter-write path to fc_link or to any tool ([F1]);
- passes `--enable-setpoints`, or tries to unlock the setpoint gate on a
  real FC (B-D1; the Cubie launcher refuses it);
- puts the UI token, a password, a host address or a binding phrase in the
  repository, a log it commits, or a chat message;
- changes a fenced file without a decision row (section 4).

**The emergency stop** (FC README sections 12.1 and 12.3, radio README
section 6). The Pocket switches are proposals (B-D18). SD up is "disarmed"
(channel 5 low); SD down is "armed".

| When | Samuel does | Channel | What the FC does |
| --- | --- | --- | --- |
| In flight | Tap SE and let go | 7 high, latched by the radio | Stage 1: LAND where it is, down at 0.5 m/s |
| Stage 1 | Move no other switch | 7 stays high | The landing continues. A move of the mode switch, an RTL or other mode command over MAVLink (not GUIDED: B-D15), a fence action or channel 7 low ends it |
| Stage 1 | Let go, then press and hold SE until the siren, 2 s or more after the tap | 5 low, latched | Stage 2: motor outputs stop 0.2 to 0.3 s after the FC reads it, in any mode. The FC disarms 5 s later. Channel 5 high before that starts the motors again |
| Any time | SD up ("disarmed") | 5 low | The motors stop at once, with no wait |
| After stage 2 from the button | Also SD up | 5 low | The motors stay stopped after a transmitter restart (B-F84) |
| Transmitter restart | Move no switch. Press RTN on each screen | 7 high from the first frame when SD is down (B-D16) | Stage 1. The button starts again: the first press after a start never gives stage 2 (B-F93) |
| On the ground, after a stop | SC up (ALT_HOLD), SD up, throttle low, hands off SE. Wait for the "tada" tone (6 s), then 5 s more | 7 low | The stop is cleared (the reset). The FC goes to the mode of the mode switch |

The source of these rules is `pilot_rules` in
`v2/deploy/radio/channel_contract.yaml`; radio README section 6 and FC
README section 12.3 hold the same words (B-D17). If this table differs, the
yaml file holds.

Neither stage acts during a radio link loss. FC README section 12.4 (both stages before each
flight) needs propellers on, so it is not part of this session. If
something moves that should not: stage 2, then Samuel disconnects the
battery.

## 3. What the agent can reach

| Device | Link | What the repo says | Not known, ask Samuel |
| --- | --- | --- | --- |
| FC (Matek H743-SLIM V4) | USB, MAVLink on SERIAL0 | Firmware target `MatekH743` (not `-bdshot`), ArduCopter 4.7.x (FC README section 1). Mission Planner is the ground station the README uses; QGroundControl only with a version that shows the comparison (section 6) | The device path on his computer (Linux often `/dev/ttyACM<n>`, macOS `/dev/cu.usbmodem<...>`). His OS and ground station and their versions. The firmware version he flashes |
| The Cubie (Radxa Cubie A7S) | SSH and `scp`/`rsync` as `<user>@<board-address>` | Radxa Debian 13 image in the bring-up. Needs `sudo`. No real-time clock: times can be wrong (Cubie README sections 2, 8). UI at `http://<SKYWEAVE_UI_HOST>:8080/` | The host name, user and address. Wired or Wi-Fi. Which kernel runs (NPU kernel or the one with Wi-Fi, Cubie README section 2). Whether an access point exists |
| The Cubie's UART to the FC | FC SERIAL1 (UART7, pads TX7, RX7, GND), MAVLink2, 921600 baud, 3 wires, no RTS/CTS | `SERIAL1_PROTOCOL` 2, `SERIAL1_BAUD` 921, `BRD_SER1_RTSCTS` 0 (FC README sections 2, 3.2). The Cubie side is found with Cubie README section 5.2 | The device name on the Cubie (`ttyAS<n>` is likely). Whether the pin logic voltages agree (B-F15) |
| RadioMaster Pocket | USB as a drive (its SD card: `MODELS/`, `SOUNDS/en/`), or EdgeTX Companion 2.12.5 | The model file is for EdgeTX 2.12.5 (radio README section 7). Internal ExpressLRS module, CRSF | His EdgeTX version. His ExpressLRS version, packet rate, switch mode, "Arm using", Model Match (radio README section 11, points 3 and 4). Which drive name the radio gets |
| ExpressLRS receiver | Only through the FC: RC input on SERIAL7 (USART6, pads TX6, RX6), CRSF | `BRD_ALT_CONFIG` 1, `SERIAL7_PROTOCOL` 23, `RC_PROTOCOLS` 512, `RC_OPTIONS` bit 13 for 420 kbaud (FC README sections 3.2 and 3.3). The agent sees channels as `RC_CHANNELS` or on the Radio Calibration screen | The receiver model and firmware. The wiring (not recorded, FC README section 1). Binding is not in the repo |
| GPS, compass | Through the FC | NEO-M9N on SERIAL3 (USART2); QMC5883L on I2C (FC README section 1) | The GPS wiring. The compass orientation (section 7 of this file) |

The read-back of section 5 step BS-04 and the ground station cannot share
the USB port at the same time. Close the ground station's connection
first.

## 4. Fences for a local agent

| Fence | Source |
| --- | --- |
| `v1/` is read-only | `CLAUDE.md` |
| A contract clause changes only with a decision row in section 11 of `DRONE_CONTRACTS_D0.md`, committed before the code that uses it | `CLAUDE.md`; contract change rule; E2 brief section 0 |
| Labels: Chosen, Provisional, Measured, Deferred, Rejected. Nothing is Measured. The agent never promotes a label. It records the reading and proposes a label to Samuel | `CLAUDE.md` |
| fc_link has no parameter-write path | [F1]; V-D7 |
| Loading the parameter file is the operator's step with a ground station. No repository code writes a parameter, with one exception from SIM-D7: the motor bench dashboard sets the six session parameters of the simulator data capture (and sets them back) at Samuel's click, never an agent's. `check_params.py fc` only reads; it is not fc_link | FC README section 6; B-D4; B-F96; SIM-D7 |
| No real-FC sends beyond [F1] (c): the companion's stream requests, heartbeat, tones and exit requests | [F1] (c); B-D1 |
| Gate scenes S1 to S6 and their seeds never change. Never tune on gate seeds | `CLAUDE.md`; E2 brief section 7 |
| Nothing from `_local/` enters the repo | E1 brief section 7; E2 brief section 0 |
| The detection line (D8, C-004) stays parked | `CLAUDE.md` |

`.gitignore` excludes `_local/`. Check it on Samuel's checkout before the
first record: `git check-ignore -v _local/x` must print the `.gitignore`
line.

## 5. The order of the session

"Yes" marks a step that needs Samuel's yes (section 2). Record everything
under `_local/bench/<date>/` with the step ID in the file name.

| Step | What to do | Procedure and pass line | Record |
| --- | --- | --- | --- |
| BS-00 | `git pull`, the `git log` check of section 1, then the software checks of section 9 | This file, sections 1 and 9 | Commit hash; lint and fast tier output |
| BS-01 | Checks before first power: propellers off; wiring against FC README section 2 | FC README section 2 (checks 1 to 12, with checks 2, 3, 4 for the UARTs); section 7, step 1 | Which UART each device is on; RTS/CTS wired or not |
| BS-02 | Yes. Flash the FC; check the sensors | FC README section 7, step 2; section 2, check 1 | Firmware file name and version; two IMUs and the barometer seen, no "hardware" pre-arm message (B-F23) |
| BS-03 | Yes. Save the FC's parameters, reset, load the file, reboot, compare again until no difference | FC README section 6, steps 1 to 8; section 7, step 3 | The saved file (the way back); each "does not exist" message |
| BS-04 | The read-back compare, after BS-03 and again after each step that changes parameters | `check_params.py fc` (FC README section 6; B-F96). Pass: exit 0. After BS-07 a `COMPASS_ORIENT` difference is expected (the calibration writes it) | The dump, the printed output, the exit code, the firmware line |
| BS-05 | The checks that need no battery | FC README section 7, step 4 (section 2, checks 2, 3, 4, 5, 11, 12) | Each check |
| BS-06 | Yes. Load the Pocket model. Radio part A, the transmitter alone. Needs no FC; it can run any time after BS-00 | Radio README section 7 (steps 1 to 9); section 8, part A (all steps, A1 to A48; A39 to A48 are the only checks of the start rules of B-D16 and B-F93 on a real radio) | EdgeTX and ExpressLRS versions; each step; the A31, A44 and A48 times |
| BS-07 | Yes. Calibrations: accelerometer, level, compass, radio. The radio calibration needs BS-06 first | FC README section 7, step 5; section 2, check 6 | `COMPASS_ORIENT`; then BS-04 again |
| BS-08 | The receiver and switch check | FC README section 7, step 6 | Channel values in us; the RC-lost message |
| BS-09 | Radio part B, the transmitter with the FC, the steps that need no armed FC. See the note under this table | Radio README section 8, part B (B1 to B20; the steps with "FC armed" wait for BS-11) | Each step; B12 |
| BS-10 | The emergency stop check, the steps that need no armed FC | FC README section 12.7, steps 1 to 7, 14 and 15 (step 8 arms: after BS-11; steps 16 and 19 need a GPS position) | Each FC message |
| BS-11 | Yes (battery, so the ESC has power). The battery voltage check. Then, each with Samuel's yes, the steps that need an armed FC: radio B8, B10, B17 to B20 and FC 12.7 step 8 | FC README section 7, step 7; section 2, check 7; the note under this table | Multimeter voltage against FC voltage; B10 (receiver output on a link loss); the B17 times |
| BS-12 | Yes. The Cubie install and configuration | Cubie README sections 4 and 5 (5.2 finds the UART) | Bundle commit (`/opt/skyweave/app/REVISION`); `systemctl --version`; the UART name |
| BS-13 | Yes. The Cubie link check | Cubie README section 7, items 1 to 14; FC README section 7, step 8 | Each item; the recordings (Cubie README section 8) |
| BS-14 | Yes. The Cubie-loss check | FC README section 11.3, steps 1 to 6 and 8; section 11.4 | Each FC message and its time |
| BS-15 | Yes. The restart-delay check (B-D9) | FC README section 11.3, step 7; Cubie README section 6.1, "Bench check" | The `systemctl show` line; the journal lines; three delays and the SIGTERM case |
| BS-16 | Only on Samuel's yes, after all of the above: motor power, propellers off, the motor test | FC README section 7, step 9; section 2, checks 9 and 10 | Motor order, spin direction, the lowest reliable percent |
| BS-17 | Only on Samuel's yes: the emergency stop with motor power, propellers off | FC README section 12.7, steps 9 to 13 and 16 to 19; radio README section 8, part C (C1 to C4) | Times from film; how the ESC stops (brake or free run) |
| BS-18 | Save the FC's parameters again; BS-04 again | FC README section 7, step 10 | Each value that changed, and why |

**Steps that need an armed FC.** From the ArduCopter 4.7.0 source, not run
on hardware: the baseline FC does not arm on USB power alone (the battery
reads below `BATT_ARM_VOLT` 22.1) and does not arm without a position (the
circle fence: `Fence requires position`). So a step that says "FC armed"
needs a battery and a GPS fix. A battery is power on the ESC: it needs
Samuel's yes, and the propellers are off. If the FC refuses to arm, record
the message; that is a result, not a fault. Do not change a parameter to
make it arm.

**Step numbers.** If a step number here is not in the README, the README
holds: do every step of the named part, and record the difference.

## 6. How to record

- **Raw logs** go under `_local/bench/<date>/` (for example
  `_local/bench/2026-11-30/BS-04-fc-params.param`): ground station logs and
  parameter saves, the read-back output (`... | tee BS-04-fc-check.txt`),
  Cubie journal excerpts and recordings, photos and films. Nothing there
  enters the repo.
- **Versions, once per session:** the FC board and the firmware line from
  BS-04, the Pocket's EdgeTX version, the ExpressLRS versions of the
  module and the receiver, the Cubie OS image, kernel and systemd version,
  and the repo commit of the Cubie bundle.
- **Each result is a finding row** in contract section 11.4, after the rows
  that are there, from B-F100 up. A row holds: the date; the hardware and
  firmware versions; the step ID (BS-nn and the README step, for example
  "BS-09, radio README B17"); the reading; what it means for the baseline
  or the procedure; and "raw log in `_local/bench/<date>/`, not in the
  repo". Put no host address, user name, token, binding phrase or board
  serial number in a row.
- **The label.** The agent records the reading and proposes a label to
  Samuel. It does not write Measured by itself.
- **A bench value that differs from the baseline** changes the baseline
  only with a recorded reason: a finding row, then the parameter file and
  its README row in the same PR. A clause change needs a decision row
  first. FC README section 7, step 10 says the same.

**Evidence format: what exists.** The detection line keeps its evidence in
committed JSON files written by a `measure` subcommand
(`v2/docs/d8_evidence.json` by `python -m skyweave2.edge.report measure`,
schema `d8-evidence/4`, with the platform, the seed and the SHA-256 of the
binary it measured). A `generate` subcommand writes the report from it
(`v2/docs/D8_EDGE_REPORT.md`, which marks board rows Pending). Goldens keep
a dated record with the reason and the environment in
`golden/REGENERATION.md`. `v2/docs/D3_RENDER_BENCHMARK.md` labels one number
"Measured (recorded bench result ...)" with its `benchmark.json` archived
with the run. **The drone side has no evidence file and no `measure`
command.** Its results are finding rows and README tables. Which drone
bench result counts as "a recorded bench result", and in what file, is
open for Samuel (section 8). Do not invent a format.

## 7. Values only the bench can give

| Value | Where it is used | Step |
| --- | --- | --- |
| The `MatekH743` firmware finds the V4 sensors (two IMUs, barometer) | FC README section 2, check 1; B-F23 | BS-02 |
| The firmware version string | Every finding row; FC README section 1 | BS-02, BS-04 |
| Receiver UART, GPS UART, RTS/CTS on the companion UART | `BRD_ALT_CONFIG`, `SERIAL7_PROTOCOL`, `SERIAL3_PROTOCOL`, `BRD_SER1_RTSCTS` (FC README section 2, checks 2 to 4) | BS-01 |
| Compass orientation (`COMPASS_ORIENT`) | FC README section 2, check 6; section 3.11 | BS-07 |
| Battery voltage scale (`BATT_VOLT_MULT`: 11.0 or 10.5) | The battery failsafes (FC README section 2, check 7; B-F24) | BS-11 |
| Battery current scale (`BATT_AMP_PERVLT`) | Battery percent and the mission's floor T17 (FC README section 2, check 8). Needs a charger after a flight, so likely not this session | Later |
| Motor order and direction (`FRAME_TYPE` 1 or 12) | FC README section 2, check 9 | BS-16 |
| `MOT_SPIN_ARM`, `MOT_SPIN_MIN` | FC README section 2, check 10 | BS-16 |
| Channel values in us; the channel 6 centre (1492 to 1508 us; FC slot 1491 to 1620 us) | FC README section 12.2; radio B2 to B4 | BS-08, BS-09 |
| Times: tap to LAND, hold to channel 5 low, arm switch to motor stop | FC README section 12.7, steps 9 and 10; radio A31, C2 to C4 | BS-06, BS-17 |
| The real button's contact behaviour (breaks inside a held press) | The 0.3 s release rule (B-F87); radio section 11, point 8; B-D18 | BS-06 (A32, A35, A36) |
| The Pocket's restart time against the FC's 5 s | A lost stage 2 latch can start the motors (B-F84; FC README section 12.9, point 14) | BS-09 (B17, B18) |
| The time from a start of the Pocket to the first possible stage 2 from the button (model: 5.0 s; emulation of the fast ticks: 2.56 s) | `start_settle_s` 3.0 s (B-F93, B-F95) | BS-06 (A44, A48) |
| Keys and time from power button to main view after a restart | The pilot's restart rule (radio README section 6) | BS-06 (A24) |
| The latch over a switch-off and over a power loss | B-D16 builds on it | BS-06 (A24 to A27), BS-09 (B13, B14) |
| What the receiver sends on a link loss (it must send nothing) | FC README section 12.2, "Link loss"; B-F46 | BS-09 (B10), BS-10 |
| Whether the FC arms when the transmitter comes on with SD down | FC README section 12.9, point 6; section 12.5, row 43 | BS-09 (B11, B12) |
| What the ExpressLRS module does with channel 5 high | FC README section 12.7, step 18; B-F77 | BS-17 |
| How the AM32 ESC stops the motors (brake or free run) | FC README section 12.7, step 9 | BS-17 |
| Whether the FC takes the bench vehicle for "landed" in LAND | FC README section 12.7, step 10 | BS-17 |
| The UART device name and logic levels on the Cubie | `SKYWEAVE_FC_DEVICE`; B-F15 | BS-12 |
| The camera USB id (`1bcf:2d50` expected) | The udev rule (Cubie README section 5.4) | BS-12 |
| The systemd version on the Cubie (254 or newer for `RestartSteps`) | Cubie README section 6.1; B-F53 | BS-12, BS-15 |
| The companion's start time and the restart gap (5.0 s or more) | B-D9; B-F53 | BS-15 |
| The board's start time after a power loss (more than 3 s) | Cubie README section 6.1; B-F53 | BS-13 (item 13) |
| Heartbeat timing under load, the real UART, the FC's failsafe time (3.0 to 3.3 s in SITL) | B-D5; B-F39 | BS-14 |
| The system ID of Samuel's ground station (must not be 1) | FC README section 11.5, point 5 | BS-14 |
| Attitude age below 100 ms | `attitude_bound_ms` (contract section 9) | BS-13 (item 8) |
| percepd frame time on the Cubie's CPU | B-F12 | BS-13 (item 11) |

Not bench values: the hover throttle and the start tune (FC README section
8, first hover).

## 8. Open decisions with Samuel that touch the bench

| Point | Where | Note |
| --- | --- | --- |
| Controls and press times | B-D18; radio README section 11, points 1, 2 | Stand "for now". He may change them with the radio in his hands |
| A contact break inside press 2 | B-D18; radio README section 11, point 8 | The bench test of the real button comes first |
| A restart with the arm switch high comes back in stage 1 | B-D16; radio README section 11, point 6 | "For now". The bench decides if it stays |
| After a start the first press never gives stage 2; the settle time of 3.0 s | B-F93, B-F95 | The cloud session's rule inside B-D16 and B-D17. Reported to Samuel on 2026-11-29; he has not answered yet |
| One table of pilot rules, the same everywhere | B-D17 | Built. "Land again" from the button is Deferred |
| `RC_OPTIONS` 8738, `FLTMODE_GCSBLOCK` 16 | B-D14, B-D15; B-F90, B-F91 | Decided and in the file. With 8738 a joystick through a ground station does nothing |
| More bits of `FLTMODE_GCSBLOCK` | B-F91 | Open. 13 other modes still pass over MAVLink and end a landing. GUIDED_NOGPS (bit 15) is the one that gives control back to the Cubie |
| EdgeTX version; ExpressLRS settings | Radio README section 11, points 3 and 4 | Record at BS-06 |
| The mode switch in stage 1 | Radio README section 11, point 5; FC README section 12.9, point 4 | Proposal: it stays free, with the pilot rule |
| The checklist at model start | Radio README section 11, point 9 | As built: plain text that RTN leaves |
| A transmitter that comes on with the arm switch high arms the vehicle | FC README section 12.9, point 6 | No FC parameter against it |
| The yaw stick (`ARMING_RUDDER` 2) | FC README section 12.9, point 12 | It still arms while channel 5 is high |
| A lost stage 2 latch | FC README section 12.9, point 14 | Recommendation: after stage 2 from the button, also SD up |
| FC reboot and the companion | FC README section 9, point 3 | Start the companion again after each FC reboot, or set `MAV2_*` rates |
| Restarts by the operator do not wait | FC README section 11.5, point 1; Cubie README section 6.1 | `systemctl restart` only with the vehicle disarmed |
| The battery current scale | FC README section 9, point 2 | Battery percent is wrong until then |
| Which kernel on the Cubie; the access point | Cubie README section 2 | Not made by the install |
| The evidence format for drone bench results | Section 6 of this file | No drone evidence file exists |
| Running the `fc` read-back on the Mac host | Section 9 of this file | E2 brief section 0 sends tests and SITL through Docker. The read-back is neither, and Docker on a Mac cannot reach a USB device |

## 9. Software checks on Samuel's computer

The commands in `CLAUDE.md` and `v2/docker/sitl/README.md` are the source.
Run `v2/docker/sitl/run.sh` from the repo root (it works in `v2/` inside
the container); run the other commands from `v2/`. Radio README section 12 puts the
cloud machine's run wrapper in front of its commands. That wrapper does
not exist on Samuel's computer: leave it out.

| Check | macOS (Apple silicon) | Linux x86-64 |
| --- | --- | --- |
| Drone fast tier | `v2/docker/sitl/run.sh fast` (E2 brief section 0: tests through Docker on the Mac) | `uv run pytest tests/drone -m "not slow and not sitl"` with the environment lines of the SITL README, "Without Docker on Linux x86-64" |
| SITL tier (needs Linux x86-64, [F1] pin of ArduCopter 4.7.0) | `v2/docker/sitl/run.sh pytest tests/drone -m sitl -k "not test_s_gate"`. One-time setup: SITL README, "One-time setup" | `uv run pytest tests/drone -m sitl -k "not test_s_gate"` |
| The read-back tests (B-F96) | `v2/docker/sitl/run.sh pytest tests/drone/test_f_fc_readback.py` | `uv run pytest tests/drone/test_f_fc_readback.py` |
| ruff | `uv run ruff check src tests deploy` | The same |
| Parameter file lint | `python3 deploy/fc/check_params.py lint` (standard library only) | The same |
| Radio checks | `v2/docker/sitl/run.sh pytest tests/drone/test_f_radio_estop.py`; `v2/docker/sitl/run.sh shell -c "python deploy/radio/estop_reference.py check"` | `uv run pytest tests/drone/test_f_radio_estop.py`; `uv run python deploy/radio/estop_reference.py check` |

The `fc` read-back runs on the host, because it needs the USB device. It
needs no `uv sync` and imports nothing from the package:

```bash
cd v2
mkdir -p ../_local/bench/<date>
set -o pipefail
uv run --no-project --with pymavlink==2.4.50 --with pyserial \
  python deploy/fc/check_params.py fc --connect <device> \
  --dump ../_local/bench/<date>/BS-04-fc-params.param | tee ../_local/bench/<date>/BS-04-fc-check.txt
echo "exit code of the check: $?"
```

Read the exit code from the last line. Without `pipefail` the shell gives
the exit code of `tee`, which is always 0. `set -o pipefail` works in bash
and in zsh.

Keep the pymavlink version equal to the one in `v2/uv.lock`. Exit 0: every
line equal. 1: a line differs. 3: a line is not on the FC. 2: no
connection or no autopilot heard. It sends only a ground-station heartbeat
(system 255), `PARAM_REQUEST_LIST` and `PARAM_REQUEST_READ`. It ran on the
pinned SITL (over TCP and over a pseudo-terminal), never on a real FC
(B-F96).

The E1 gate and the probe batch are not bench work. Run them only when
Samuel asks.

## 10. How to hand back

- One branch and one PR per topic, from `main`. Never push to `main`.
- The PR description carries the hand-off. A file named `*_HANDOFF.md`
  is blocked by `.gitignore`.
- The PR names each decision and finding ID it adds or uses (B-F100 and
  up, B-D20 and up).
- A decision row gets its own commit, before the code that uses it.
- Before the PR: fast tier green, ruff clean, `check_params.py lint` with
  0 failed, and no file from `_local/` in the diff.
- Plain, short sentences in docs and PR text.
