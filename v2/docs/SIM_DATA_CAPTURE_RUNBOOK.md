# Simulator data capture (before Samuel is away)

Date: 2026-12-18. For Samuel at the bench, with or without a local agent.
The aim is to bring home the raw data that a simulator needs, while the
hardware is on the table. The analysis can wait; the raw data cannot.

The rules of `DRONE_BENCH_RUNBOOK.md` section 2 hold here (Samuel does each
physical action and gives his yes for each step that moves a motor or
writes to the FC). This file adds one step with a propeller on (SC-05). It
is Samuel's named step, as rule 1 of that section asks.

## 1. State on 2026-12-18

| Item | State |
| --- | --- |
| Wiring | All wired but the Cubie step-down regulator (Samuel, 2026-12-18). Section 8 has the wiring as the repository knows it |
| Motors | All four turn. Order and spin direction are not checked (BS-16 is open) |
| Frame | Not fully assembled. No final weight, no balance test |
| Mass and center of mass | From CAD for now (SIM-D2; V-F6 holds the numbers) |
| Scale | None. The MacBook trackpad is the force sensor (SIM-D4) |
| Battery resistance | Assumed, not measured (SIM-D3) |
| ESC data | The baseline has no ESC telemetry (fc README section 3.4). The 8-pin plug has a telemetry pin; section 4 says how to try it |
| Simulator | Isaac Sim, built later (SIM-D1). This session only collects the data for it |
| This MacBook | QGroundControl and TrackWeight are installed. No FC was on USB when this was written |

Nothing here is Measured. A reading becomes a finding row first
(`DRONE_BENCH_RUNBOOK.md` section 6); the label is Samuel's.

## 2. What each capture feeds

| Capture | What it replaces | Step |
| --- | --- | --- |
| IMU noise and bias at rest, with the temperature | The simulator's gyro and accelerometer noise | SC-02 |
| Barometer drift at rest | The simulator's barometer noise and drift | SC-02 |
| GPS scatter at rest | The simulator's GPS noise | SC-02 (needs sky) |
| FC loop time | Loop rate and its spread (`PM` log rows) | SC-02 |
| Thrust against motor command | `propExpo`, `hoverThrOut`, thrust-to-weight; `MOT_THST_EXPO`, `MOT_THST_HOVER` | SC-05 |
| Motor speed-up time | `slew_max` and the motor lag of the simulator | SC-05 (the raw samples), SC-06 |
| Attitude age on the real UART | `attitude_bound_ms` 100 ms; the simulator's link delay | SC-08 |

## 3. Things to have

- This MacBook, with a second way to move the pointer (a mouse) if you can.
- A board 60 to 80 cm long, a round pencil or dowel, tape, clamps or bolts.
- A bolt for the tip, kitchen foil and a piece of wire.
- A reference mass that you know without a scale: a closed 500 ml water
  bottle (about 510 g), a closed 355 ml drink can (about 385 g), or US
  nickels (5.00 g each).
- A solid barrier between the propeller and the MacBook (a thick board).
- An SD card in the FC (`LOG_BACKEND_TYPE` 1).
- A phone on a stand, for film with sound.
- Eye protection.
- A folder `_local/bench/<date>/`. Nothing from it enters the repo.

## 4. FC settings for this session

Samuel sets these with QGroundControl, as for every parameter (fc README
section 6). The baseline file does not change. Save the FC's parameters to
a file first.

| Parameter | Baseline | Session | Why |
| --- | --- | --- | --- |
| `LOG_DISARMED` | 0 | 1 | The FC must log while it is not armed |
| `LOG_BITMASK` | 180223 | 442367 | Adds bit 18, Fast IMU: IMU rows at the loop rate, not at 25 Hz |

To try ESC telemetry on the plug's `Rx8` pin (optional; if nothing comes,
go on without it):

| Parameter | Session | Why |
| --- | --- | --- |
| `SERIAL5_PROTOCOL` | 16 | UART8 (pin `Rx8` of the ESC plug) reads ESC telemetry |
| `SERVO_BLH_AUTO` | 1 | The FC asks the motor outputs for telemetry (from memory of the parameter's text; check it in QGroundControl) |
| `SERVO_BLH_POLES` | 14 | The V2207 has 14 magnets. Count them to make sure |
| `SERVO_BLH_TRATE` | 10 | Default. One ESC answers at a time |

Restart the FC after these. If it works, the log has `ESC` rows and the
thrust tool prints a motor speed. AM32 must have its telemetry on; that is
in the AM32 configuration tool.

After the session set every one back, then do BS-04 (the read-back must
give exit 0 again, or only the differences that were there before).

To check that a log holds what is needed, from `v2/`:

```bash
.venv/bin/mavlogdump.py --types PM,BAT,BARO,GPS,IMU ../_local/bench/<date>/<log>.bin | head -40
```

Rows of each type must print. No tool here reads the logs further yet
(SIM-F6): keep the `.bin` files.

## 5. The steps

| Step | What | Record |
| --- | --- | --- |
| SC-01 | No scale, so no part masses. Skip. CAD holds (SIM-D2) | - |
| SC-02 | Static log, 30 minutes. FC cold at the start, vehicle still and level, propellers off, power from USB. With a view of the sky if possible, for the GPS. Do not touch the table. This runs by itself: start it first and build the rig meanwhile | The `.bin` log. The room temperature. Whether the GPS had a fix |
| SC-03 | Yes. BS-16 first: motor order and spin direction, propellers off (fc README section 7, step 9; QGroundControl, Vehicle Setup, Motors). A motor that turns the wrong way gives a wrong thrust curve | As BS-16 |
| SC-04 | Build the rig (section 5.1). Check it with `probe`. Film it | A photo; what `probe` shows |
| SC-05 | Yes, for each run. The thrust test, one propeller on (section 5.2) | `SC-05-thrust.csv`, `SC-05-thrust-raw.csv`, the `.bin` log, the film |
| SC-06 | The phone films SC-05 with sound from 0.5 m, out of the propeller's plane | The film. The blade sound gives the motor speed against time (3 blades); the analysis is later work |
| SC-08 | Yes. The Cubie link check, BS-13 item 8, for 5 minutes with percepd running and 5 minutes with it stopped. The Cubie on its own supply | The recordings (Cubie README section 8), copied to the laptop |
| SC-09 | Save the FC's parameters. Set the session parameters back. BS-04. Copy every log and film to `_local/bench/<date>/` and to one more place | The saved parameter file; the exit code |

### 5.1 The rig: a lever onto the trackpad

The board is a lever. It keeps the MacBook away from the propeller and
keeps the force on the pad small.

```text
   pivot        motor under test                        tip on the trackpad
     |               |                                          |
     o===============#==========================================v
     ^  8 to 10 cm   ^            50 to 70 cm                   ^
  pencil under    vehicle, upside down,                  bolt head with foil,
  the board end   the motor past the board's edge        wire to the MacBook case
```

- **The pivot.** One end of the board lies on a round pencil that is taped
  to the table. Tape the board to the table there, as a hinge.
- **The vehicle, upside down,** fixed to the board near the pivot. The
  thrust then pushes the board down and the air leaves upward. The motor
  under test stands past the side edge of the board, so that the air comes
  to the propeller freely.
- **The tip.** At the far end a bolt points down onto the middle of the
  trackpad. The pad gives a force only while it sees a touch. Wrap the
  bolt head in foil and join the foil with a wire to the MacBook's metal
  case. If the pad does not see that as a touch, rest one finger lightly on
  the pad instead; that is less exact.
- **The lever ratio** is the two lengths: with 8 cm and 64 cm the pad gets
  one eighth of the thrust, so 1.5 kg of thrust is about 190 g on the pad.
  You do not need to measure it: the reference mass does (section 5.2).
- **The barrier** stands between the propeller and the MacBook. The
  MacBook's screen is out of the plane of the propeller.
- **One propeller only**, on the motor under test. The other three motors
  have none. It is the correct propeller for that motor's direction (an
  `R` on the hub marks the reverse ones, V-F6) and it is tight.
- Wires and straps tied down. Nothing loose within 1 m.
- Stand out of the plane of the propeller. Eye protection on. The battery
  plug in reach without a hand near the propeller.

**The pointer.** A hard push on the pad is a click, where the pointer is.
With the rig on the pad, put the pointer on the Terminal window and leave
it there. Do not use a slider of QGroundControl with the rig on the pad:
the push of the thrust would hold the slider. This is why the tool sends
the motor test itself (SIM-F10).

Check the pad first. From `v2/`:

```bash
python3 deploy/bench/trackpad_scale.py probe
```

It prints the force five times per second. Push on the board at the motor
by hand: the number must go up and come back.

### 5.2 The thrust test

Close QGroundControl first: one program holds the FC's USB port. Then,
from `v2/`, one command for each motor (A, then B, C, D; the letters are
the motor test's order). `--fc auto` finds the FC's USB port:

```bash
uv run --no-project --with pymavlink==2.4.50 --with pyserial python deploy/bench/trackpad_scale.py run --motor A --fc auto --out ../_local/bench/<date>/SC-05-thrust.csv
```

What it asks, in order:

1. **Tare.** The rig rests, the motor is stopped. Enter.
2. **Reference mass.** Type its grams. Put it on the board at the motor
   under test. Enter. Take it off. Enter. The tool now turns the pad's
   units into grams of thrust at that motor.
3. **Each step** (10 to 100 %). Enter turns the motor for 4 s; `s` skips
   the step; `q` stops. The FC ends each run by itself at the time limit.
   Ctrl-C asks for 0 %.
4. Move the propeller to the next motor. Run the command again with the
   next letter. Charge or change the battery after two motors.

If the rig moves or a reading jumps, stop there; a test that stops at
60 % still gives a curve. Every sample of every run is in
`SC-05-thrust-raw.csv`; the rise at the start of a run holds the motor's
speed-up time.

Then, from the repo root:

```bash
python3 v2/deploy/bench/thrust_curve.py _local/bench/<date>/SC-05-thrust.csv --json _local/bench/<date>/SC-05-thrust.json
```

It prints, for each motor and for all four, the thrust at full command, the
curve exponent, and the hover point at the given mass. It sets nothing.

**Without `--fc`** the tool sends nothing and only reads the pad; a person
starts each run in the ground station. Mind the pointer (section 5.1).
TrackWeight shows the same force, to read by eye.

**What the motor test does (source of ArduCopter 4.7.0, read 2026-12-18;
not seen on the bench).** It arms the motors for the test and turns the
radio and ground-station failsafes off until the test ends. It refuses to
start with `Motor Test: Motor Emergency Stopped` after the arm switch has
moved to low since the FC started (`RC5_OPTION` 165). It refuses with
`RC not calibrated` before the radio calibration. Percent is a straight
line from `MOT_PWM_MIN` to `MOT_PWM_MAX`. The tool prints what the FC
says; record it.

### 5.3 The motor bench console (no thrust sensor)

Samuel's first test of 2026-12-18: the vehicle fixed to a board with weight
on it, the motors run one at a time, the AM32 data recorded. It gives motor
speed against command, the voltage sag and the speed-up time. It gives no
thrust: the thrust comes later from the maker's table at the same RPM, from
the trackpad rig (section 5.2), or from the first hover.

The session parameters of section 4 can be set from the dashboard (below,
"The session's steps"), or in QGroundControl: save the parameters, set the
session parameters, restart the FC. **Quit QGroundControl** before the
tool starts: one program holds the port. From `v2/`:

```bash
uv run --no-project --with pymavlink==2.4.50 --with pyserial python deploy/bench/motor_bench.py check
```

`check` only reads. It shows the session parameters against section 4, the
battery voltage, whether ESC telemetry arrives (this needs the battery on
the ESC), the motor outputs, the radio, and the logs on the FC's SD card.
Its last lines say yes or NO for each. Go on when ESC telemetry says yes, or
with the phone recording sound if it stays NO. "The FC writes a log now" is
yes only if a log grew while the check looked; UNVERIFIED means that logs
are on the card but none grew, so pull the card after the first run and
look for a new file.

```bash
uv run --no-project --with pymavlink==2.4.50 --with pyserial python deploy/bench/motor_bench.py spin --out ../_local/bench/<date>
```

`spin` is a prompt:

| Type | What happens |
| --- | --- |
| `A 10` | Motor A at 10 % for 4 s. RPM, voltage, current and output print twice per second |
| `A 30 2` | The same at 30 % for 2 s. The limit is 5 s; the FC ends each run by itself |
| `sweep A` | 10 to 100 % in steps of 10, with a question before each step |
| `status` | The telemetry now |
| `q` | End |
| Ctrl-C in a run | Asks for 0 % |

What it keeps, in the folder of `--out`:

| File | Holds |
| --- | --- |
| `motor-runs.csv` | One row for each run: motor, percent, the FC's answer (`status`), settled RPM, lowest voltage, highest current, ESC temperature, output. A run that the FC refused has its row, with the refusal and no readings. A value that did not arrive in the last 0.5 s is empty, not the last number |
| `motor-raw.csv` | Every sample of every run, 10 per second |
| `motor-session-NN.tlog` | Every MAVLink message of the session. A ground station can open it |
| `session-log.csv` | One row for each session step from the dashboard: each parameter set and its old and new value, the check's answers, a restart, the static capture's start and end with the sensors, motor places and directions, notes |
| `fc-params-before-NN.param`, `session-params.json` | Every parameter as it was before the first setup, and the six old values that "Set back" writes |
| `calibration-log.csv` | One row for each calibration request from the dashboard: the time in the session, the request, the FC's answer, the result as read back |
| On the FC's SD card | The `.bin` log, with `LOG_DISARMED` 1. Pull the card after the first run and look that the file is there |

**The dashboard.** `spin` also opens a window, "SkyWeave motor bench",
beside the terminal. It shows the same data live: each motor's speed,
output and ESC temperature, the battery voltage and current, a chart of
the last 60 s, the FC's attitude, the table of runs with the FC's answer,
the FC's messages, and whether the session log grows. A stale value is a
dash. `--no-ui` leaves it out. Without the window, the same page is at the
address that `spin` prints; that address ends in this session's key, and a
page opened without the key only shows. A window left open from an earlier
`spin` holds the old key: it says so and its buttons do not work. Close it.
The window that `spin` opens ends by itself when that `spin` ends.

The telemetry comes by FC output. The page takes each output's motor letter
and place from the FC's own `SERVOn_FUNCTION` values (QUAD X), which `spin`
reads at its start and prints, so a remap on the FC moves the names with it.
A test letter is the place in the FC's test order, clockwise from the front
right, not the motor number (SIM-F20, SIM-F22).

**The session's steps on the dashboard (SIM-D7).** The top panel holds the
steps around the motor runs, in their order. Like every button they are
locked until the lock is clicked.

| Button | What happens |
| --- | --- |
| Set up logging | Every parameter of the FC goes to `fc-params-before-NN.param`, the six session parameters' old values go to `session-params.json`, and then the session values of section 4 are set: two for logging, and four for ESC telemetry while the box is ticked. Only a parameter that differs is sent. Nothing is set while the FC is armed, or when the list of every parameter came in short |
| Restart FC | The FC restarts and the tool opens the port again by itself. The ESC telemetry parameters need it |
| Run check | The `check` command's three answers: the parameters, whether ESC telemetry arrives, whether a log on the SD card grows |
| Start (static capture) | A timer for SC-02. It writes down GPS, barometer and IMU temperature at its start and end. The samples are in the `.tlog` (10 per second) and in the FC's own log. Stop ends it |
| Record, Add note | Where a motor sits and which way it turns (the FC cannot know), and free notes such as the room temperature |
| Save every parameter to a file | `fc-params-NN.param`, for SC-09 |
| Set back | The six parameters go back to the values in `session-params.json`. Restart the FC after it, then BS-04 |
| Reconnect | Opens the port again after the FC was powered off and on by hand |

The tool sets these six parameters and no other, each to its session value
or back to its old one. Every step is a row of `session-log.csv`. The logs
on the SD card still come off with the card: MAVLink is too slow for them.

**Control from the dashboard (SIM-D6).** The window's buttons do what the
prompt does, and the calibrations. They are locked when the page opens:
press "Locked: click to unlock" first. Stop (or the Esc key) works at any
time. `--no-control` leaves the buttons out.

| Button | What happens |
| --- | --- |
| Run once | One motor test: the chosen motor, percent and time (5 s at most). The same row and samples as a typed run |
| Run cycle | Motor tests on one motor from the first percent to the last, with a rest between them. One click starts all of its steps. It ends at Stop, at a step that the FC did not accept, and 3 s after the window stops asking for data (a closed window) |
| Stop | No further step, and 0 % for the motor that runs |
| Gyro, Barometer, Level | One request each. The FC does the calibration and answers at its end |
| Accelerometer | Start, then for each of the six positions: place the vehicle as the page says, hold it still, press "It is in place" |
| Compass | Start, turn the vehicle about every axis until each compass is at 100 %, then "Save result" or "Cancel". The result is not saved without that press |

The FC does each calibration itself and stores its own result in its
parameters. The tool sends the request and no parameter value. Each request
and the FC's answer is a row of `calibration-log.csv` in the folder of
`--out`, with the result's parameters as read back afterwards. A calibration
is refused while the FC is armed. No motor runs, from the buttons or from
the prompt, while a calibration is open: the accelerometer one until the FC
reports its end, the compass one until "Save result" or "Cancel". "Abandon"
on the accelerometer only ends the page's waiting; the FC cannot be told to
stop, so the lock stays until the FC reports the end or is restarted (then
start `spin` again). Radio calibration and every parameter stay
in QGroundControl: a ground station does the radio calibration by writing
parameter values, and that is Samuel's step (bench runbook, section 4).

Two things to know before a calibration on this vehicle. The frame is not
assembled, so a level, accelerometer or compass calibration made now is for
the FC as it lies on the bench; make it again on the assembled vehicle.
And a compass calibration near the bench's metal, the motors or the MacBook
gives offsets for that place, not for flight.

The first run of each motor is at 10 % with **no propeller**: it shows the
motor's letter, its direction and that RPM arrives. Then the propeller, the
weight and the runs. One motor at a time: the motor test has no way to run
four at once, and four at full throttle is past what the battery should
give.

## 6. Not captured now

| Item | Why not now | When |
| --- | --- | --- |
| Part masses, final weight, balance test, inertia test | No scale; the frame is not assembled | After assembly |
| Battery internal resistance | Assumed (SIM-D3) | When a charger or a scale of current exists |
| Camera intrinsics, distortion | Captured on 2026-12-21 with a target on the MacBook screen (SIM-F24): `f` 1379 px, 70 degrees across. The picture's left and right edges have few points; a printed target can add them. Do it again if anybody turns the lens | Done once; edges open |
| Camera mount angle | Needs the camera on the frame | After assembly |
| Camera frame times, exposure, noise indoors | Captured on 2026-12-21 (SIM-F25) | Daylight is open |
| Detection delay on the bare, hot Cubie | Read from the board's recordings on 2026-12-21 (SIM-F23): median 1.3 to 1.4 s | Again with cooling or the NPU |
| `t_cap` offset from mid-exposure (E1-F1, B-F8) | Captured on 2026-12-21 with the Cubie's own LED (SIM-F26): indoors the middle of the exposure is 7.5 ms before the driver's stamp, and about 20 ms before `t_cap` with no detector load, about 70 ms with it | Daylight is open |
| Battery current scale (`BATT_AMP_PERVLT`) | fc README section 2, check 8 | Later; until then the log's current is not true |
| Hover throttle, vibration with propellers, drag, compass against motor current | Need a flight | First hover |
| Attitude arrival jitter | The health packet gives the age once per second only (SIM-F7) | Later work |
| Balloon size, sway, drift; wind at the site | Not on the bench | Samuel, while away |

## 7. Open for Samuel

| Point | Note |
| --- | --- |
| The tool that sends the motor test | Built on his words of 2026-12-18 (SIM-D4). It is the first repository code that can turn a motor on a real FC. His merge of the PR is his yes to keep it |
| Which ESC it is | The make and model decide where its plug has the current and telemetry wires (section 8) |
| Where Isaac Sim runs (later) | It needs an NVIDIA RTX GPU on Ubuntu or Windows 11 (SIM-F1). It does not run on a Mac or on the Cubie |
| What owns the physics (later) | ArduPilot SITL with `cone_x.json` and Isaac Sim for the picture, or Isaac Sim's physics with ArduPilot on its JSON interface (SIM-F1) |

## 8. The wiring, as the repository knows it

From the fc README, the Cubie record of 2026-11-28 and Matek's page for the
H743-SLIM V4. Nobody has checked it against the vehicle in this
repository. "Not recorded" means that the repository holds the plan, not
what was soldered.

| From | To | Carries | Parameters | Known? |
| --- | --- | --- | --- | --- |
| 6S battery | ESC power pads | Power | - | Yes |
| ESC (4-in-1, AM32, 55 A) | Four motors, 3 wires each | Motor phases | Direction is set in AM32 or by two wires | Order and direction open (BS-16) |
| FC 8-pin plug: `Vbat`, `G` | ESC | Battery voltage to the FC: its power and its voltage reading | `BATT_VOLT_PIN` 10, `BATT_VOLT_MULT` 11.0 (the board page says 10.5; check 7) | Yes, the motors turn |
| FC 8-pin plug: `S1` to `S4` | ESC signal inputs | DShot300 | `MOT_PWM_TYPE` 5; outputs 1 to 4 | Yes, the motors turn |
| FC 8-pin plug: `Curr` | ESC current output | A voltage for the current | `BATT_CURR_PIN` 11, `BATT_AMP_PERVLT` 40.0 (not this ESC's value) | Open: is the wire there on the ESC side? |
| FC 8-pin plug: `Rx8` | ESC telemetry output | Serial ESC telemetry to UART8, `SERIAL5` | Not set in the baseline (section 4) | Open: is the wire there on the ESC side? |
| FC pads `TX6`, `RX6` | ExpressLRS receiver | CRSF, USART6, `SERIAL7` | `BRD_ALT_CONFIG` 1, `SERIAL7_PROTOCOL` 23 | Not recorded |
| FC pads `TX2`, `RX2` | GPS, u-blox NEO-M9N | USART2, `SERIAL3` | `SERIAL3_PROTOCOL` 5 | Not recorded |
| FC I2C pads | Compass, QMC5883L (GY-271) | I2C | `COMPASS_ORIENT` open (check 6) | Orientation open |
| FC pads `TX7`, `RX7`, `G` | Cubie A7S header, pin 7 (TX) and pin 11 (RX) | MAVLink2, UART7, `SERIAL1`, 921600 baud, 3 wires | `SERIAL1_PROTOCOL` 2, `BRD_SER1_RTSCTS` 0 | Cubie side from 2026-11-28; the FC byte test is open |
| Step-down regulator | Cubie power | 5 V from the battery | - | Not wired (Samuel, 2026-12-18) |
| Cubie USB | Camera (`1bcf:2d50`) | Video | udev rule | From 2026-11-28 |
| FC USB | This MacBook | MAVLink, `SERIAL0` | - | Yes |
| FC SD card slot | Card | The `.bin` logs | `LOG_BACKEND_TYPE` 1 | Open: is a card in? |
| FC buzzer pad | Buzzer | [F8] tones | - | Open |

The ESC side of the 8-pin plug is the part to check: the makers do not
all use the same order. The motors turn and the FC has power, so `Vbat`,
`G` and `S1` to `S4` agree. `Curr` and `Rx8` show themselves in the first
thrust run: the log's current moves, and `ESC` rows come.
