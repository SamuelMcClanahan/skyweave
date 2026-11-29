# SkyWeave FC parameter baseline (contract B-D4)

This folder holds the ArduCopter parameter baseline for the SkyWeave cone X
quad. The operator loads it with a ground station. The companion software
never writes a parameter (contract [F1]).

**Every value here is Provisional. No value is Measured.** The file was
built on 2026-11-27 from the ArduPilot documentation, the contract and the
V-F6 airframe numbers. It was not loaded on the real flight controller (FC).

| File | Content |
| --- | --- |
| `skyweave_cone_x.param` | 134 parameters, `NAME,VALUE`, in 15 groups |
| `README.md` | This file: the reason and the source of each value |
| `check_params.py` | The checks: project rules, ArduPilot metadata, SITL read-back, read-only read-back of a real FC |

Read section 2 before you connect a battery.

## 1. What the file assumes

All of these are Provisional. They come from the owner, the CAD (V-F6) and
the E1 brief.

| Item | Assumed |
| --- | --- |
| FC | Matek H743-SLIM, firmware target `MatekH743` (not `MatekH743-bdshot`), ArduCopter 4.7.x |
| Board version | V4 (the owner confirmed this on 2026-11-28; the E1 brief §1 agrees). Section 2 has a sensor check |
| Frame | X quad, 210 mm motor diagonal, about 0.64 kg, top-heavy cone tower |
| Motors, propellers | T-Motor Velox V2207 1750KV, Gemfan 51433 (5.1 in, 3 blades) |
| ESC | 4-in-1, AM32 firmware, 55 A. DShot300. No bidirectional DShot, no ESC telemetry |
| Battery | 6S LiPo, 1300 mAh |
| Companion | SERIAL1 (UART7), MAVLink2, 921600 baud, 3 wires (no RTS/CTS) |
| GPS | u-blox NEO-M9N on SERIAL3 (USART2, pads TX2/RX2). The wiring is not recorded |
| Compass | External QMC5883L board (GY-271) on I2C. The orientation is not known |
| Receiver | ExpressLRS, CRSF, on SERIAL7 (USART6, pads TX6/RX6). The wiring is not recorded |
| Hover throttle | About 0.2 (estimate). Thrust is not measured |

ArduCopter 4.7 changed many parameter names and units. The brief and older
guides use the old names. This file uses the 4.7 names.

| Old name (4.6 and before) | 4.7 name | Change |
| --- | --- | --- |
| `ANGLE_MAX` (centidegrees) | `ATC_ANGLE_MAX` | degrees |
| `ARMING_CHECK` | `ARMING_SKIPCHK` | The checks to skip. 0 = all checks on |
| `RTL_ALT`, `RTL_SPEED` (cm) | `RTL_ALT_M`, `RTL_SPEED_MS` | m, m/s |
| `LAND_SPEED` (cm/s) | `LAND_SPD_MS` | m/s |
| `WPNAV_SPEED`, `WPNAV_ACCEL` (cm) | `WP_SPD`, `WP_ACC` | m/s, m/s² |
| `PILOT_SPEED_UP` (cm/s) | `PILOT_SPD_UP` | m/s |
| `ATC_ACCEL_P_MAX` (centideg/s²) | `ATC_ACC_P_MAX` | deg/s² |
| `PSC_ACCZ_P`, `PSC_ACCZ_I` | `PSC_D_ACC_P`, `PSC_D_ACC_I` | 0.1 times the old value |
| `PSC_JERK_XY` | `PSC_JERK_NE` | name only |
| `GPS_TYPE`, `GPS_GNSS_MODE` | `GPS1_TYPE`, `GPS1_GNSS_MODE` | name only |
| `SRn_*` stream rates | `MAVn_*` | name only |

## 2. Check before first power-on

These values depend on the wiring or on a bench measurement. The file holds
a safe default for each. Check each line. Change the value if the vehicle
is different.

1. **Board version and firmware.** Flash `MatekH743` for Copter 4.7.x. After
   the first start, make sure that Mission Planner shows two IMUs and a
   barometer with no "hardware" pre-arm message. Reseller pages say that
   the V4 board has different sensors from the V3 board (two ICM42688P, a
   DPS368 barometer) and the same pinout. The firmware source at tag
   Copter-4.7.0 names boards up to V3 (HWDEF). No check was done on a real
   board.
2. **Receiver wiring (`BRD_ALT_CONFIG`, `SERIAL7_PROTOCOL`).** The file
   expects the ExpressLRS receiver on pads TX6 and RX6. Receiver TX goes to
   RX6. Receiver RX goes to TX6. If the receiver is on a different UART, set
   `SERIALn_PROTOCOL` 23 on that port, set `SERIAL7_PROTOCOL` -1 and set
   `BRD_ALT_CONFIG` 0.
   USART6 has no DMA in the `MatekH743` firmware (HWDEF). The ArduPilot
   CRSF page says that DMA is necessary on F4 and F7 boards only; this
   board is an H7. If the RC link is not reliable, move the receiver to a
   UART with DMA.
3. **GPS wiring (`SERIAL3_PROTOCOL`).** The file expects the GPS on pads TX2
   and RX2 (USART2). If the GPS is on TX3/RX3 (USART3, SERIAL4), set
   `SERIAL3_PROTOCOL` -1. Then SERIAL4, a GPS port by default, is the
   first GPS port.
4. **Companion wiring (`SERIAL1_*`, `BRD_SER1_RTSCTS`).** The file expects
   3 wires on UART7 (TX7, RX7, GND). If RTS and CTS are connected, set
   `BRD_SER1_RTSCTS` 1.
5. **Transmitter channels (`RCMAP_*`, `FLTMODE_CH`, `RC5_OPTION`).** Set the
   transmitter to this channel order:

   | Channel | Function | Radio control |
   | --- | --- | --- |
   | 1, 2, 3, 4 | Roll, pitch, throttle, yaw (AETR) | Sticks |
   | 5 | Arm switch, and stage 2 of the emergency stop: the motor stop (B-D10, B-D12). It is also the ExpressLRS arm channel | 2-position switch, not a momentary switch. The transmitter also puts this channel low at the second press of the emergency-stop button (section 12.2) |
   | 6 | Flight mode: ALT_HOLD / GUIDED / RTL | 3-position switch |
   | 7 | Stage 1 of the emergency stop: LAND (B-D12) | The transmitter puts this channel high at the first press of the emergency-stop button and holds it there (section 12.2) |
   | 8 | Approve, read by the companion ([F7]) | 2-position or momentary switch |

   Section 12.2 says what the FC needs on channels 5 and 7. The transmitter
   setup for it is decision B-D13 (`v2/deploy/radio/`).

   ExpressLRS sends channel 5 as a 2-position channel in its Hybrid and
   Wide switch modes. Thus the 3-position mode switch cannot be on
   channel 5. Do not move the mode switch to channel 5.
6. **Compass orientation (`COMPASS_ORIENT`).** The file holds 0 (no
   rotation) as a placeholder. `COMPASS_AUTO_ROT` 2 lets the compass
   calibration find and write the orientation. After the calibration, read
   `COMPASS_ORIENT` and record it. Then check the heading against a known
   direction.
7. **Battery voltage scale (`BATT_VOLT_MULT`).** Compare the voltage in
   Mission Planner with a multimeter on the battery. The file holds 11.0,
   the firmware default for this board. The ArduPilot board page lists 10.5.
   If the true value is 10.5, the FC reads 4.8 % high with 11.0, and the
   battery failsafes come late. Do this check before a flight.
8. **Battery current scale (`BATT_AMP_PERVLT`, `BATT_MONITOR`).** The
   current signal comes from the 4-in-1 ESC. The file holds 40.0, the board
   default, which is not a value for this ESC. Get the scale from the ESC
   data, or calibrate it against a charger (mAh put back after a flight).
   If the ESC current pad is not connected, set `BATT_MONITOR` 3 (voltage
   only) and set `BATT_LOW_MAH` and `BATT_CRT_MAH` to 0. The battery
   percent that the mission reads (T17, `battery_floor_pct`) is wrong until
   this scale is correct.
9. **Motor order and spin direction (`FRAME_TYPE`, `SERVOn_FUNCTION`).**
   The file holds ArduPilot X (`FRAME_TYPE` 1): output 1 = front right,
   counter-clockwise; output 2 = rear left, counter-clockwise; output 3 =
   front left, clockwise; output 4 = rear right, clockwise (seen from
   above). Most 4-in-1 ESCs use the Betaflight order (1 = rear right,
   2 = front right, 3 = rear left, 4 = front left). If the ESC is plugged
   straight into the FC, `FRAME_TYPE` 12 (BetaFlightX) is the usual
   correction. Use the motor test (section 7, step 9) to find the true
   order. Change the direction of a motor in the AM32 configuration tool, or
   exchange two motor wires.
10. **Motor spin limits (`MOT_SPIN_ARM`, `MOT_SPIN_MIN`).** The file holds
    the ArduPilot defaults (0.10, 0.15). Measure the lowest reliable spin
    with the motor test, as the ArduPilot page "Setting motor range" tells
    you. This vehicle has much thrust for its weight, so a high
    `MOT_SPIN_MIN` removes much of the control range below hover.
11. **Emergency stop channels (`RC7_OPTION` 18, `RC5_OPTION` 165).** The
    emergency stop has two stages (section 12). Make sure that channel 5 is
    below 1200 us with the arm switch at "disarmed" and above 1800 us at
    "armed". Make sure that channel 7 is below 1200 us in normal use and
    above 1800 us after the first press of the emergency-stop button. Make
    sure that no other switch, trim or mix of the transmitter moves channel
    5 or channel 7.
12. **SD card.** Put a card in the FC. With `ARMING_SKIPCHK` 0 the FC
    refuses to arm when it cannot write a log.

## 3. The parameters

Columns: the value in the file, the reason, and the source. "Default" in the
Why column means that the value is the ArduCopter 4.7.0 default, and that
the file holds it so that an old value on the FC cannot stay. "CHECK" points
to section 2.

Source keys:

| Key | Source |
| --- | --- |
| PARAM | ArduCopter 4.7.0 parameter list: <https://ardupilot.org/copter/docs/parameters-Copter-stable-V4.7.0.html> |
| BOARD | Matek H743 board page: <https://ardupilot.org/copter/docs/common-matekh743-wing.html> |
| HWDEF | Board definition at tag Copter-4.7.0: <https://github.com/ArduPilot/ardupilot/blob/Copter-4.7.0/libraries/AP_HAL_ChibiOS/hwdef/MatekH743/hwdef.dat> |
| TUNE | "Setting the aircraft up for tuning": <https://ardupilot.org/copter/docs/setting-up-for-tuning.html> |
| MPCALC | Mission Planner "Initial Parameter Setup" formulas: <https://github.com/ArduPilot/MissionPlanner/blob/master/GCSViews/ConfigurationView/ConfigInitialParams.cs> |
| MOTRANGE | "Setting motor range": <https://ardupilot.org/copter/docs/set-motor-range.html> |
| MOTORS | "Connect ESCs and motors" (order, direction, motor test): <https://ardupilot.org/copter/docs/connect-escs-and-motors.html> |
| DSHOT | "DShot ESCs": <https://ardupilot.org/copter/docs/common-dshot-escs.html> |
| CRSF | "TBS Crossfire and ExpressLRS": <https://ardupilot.org/copter/docs/common-tbs-rc.html> |
| ELRS | ExpressLRS switch modes: <https://www.expresslrs.org/software/switch-config/> |
| AUX | "Auxiliary functions": <https://ardupilot.org/copter/docs/common-auxiliary-functions.html> |
| MODES | "RC transmitter flight mode configuration": <https://ardupilot.org/copter/docs/common-rc-transmitter-flight-mode-configuration.html> |
| FS-RC | "Radio failsafe": <https://ardupilot.org/copter/docs/radio-failsafe.html> |
| FS-BATT | "Battery failsafe": <https://ardupilot.org/copter/docs/failsafe-battery.html> |
| FS-GCS | "GCS failsafe": <https://ardupilot.org/copter/docs/gcs-failsafe.html> |
| FS-EKF | "EKF failsafe": <https://ardupilot.org/copter/docs/common-ekf-inav-failsafe.html> |
| CRASH | "Crash check": <https://ardupilot.org/copter/docs/crash_check.html> |
| FENCE | "Cylindrical fence": <https://ardupilot.org/copter/docs/common-ac2_simple_geofence.html> |
| RTL, LAND, GUIDED | <https://ardupilot.org/copter/docs/rtl-mode.html>, <https://ardupilot.org/copter/docs/land-mode.html>, <https://ardupilot.org/copter/docs/ac2_guidedmode.html> |
| PREARM | "Pre-arm safety checks": <https://ardupilot.org/copter/docs/common-prearm-safety-checks.html> |
| COMPASS | "Compass calibration": <https://ardupilot.org/copter/docs/common-compass-calibration-in-mission-planner.html> |
| EKFSRC | "EKF source selection": <https://ardupilot.org/copter/docs/common-ekf-sources.html> |
| NOCOMPASS | "Compass-less operation" (GSF yaw): <https://ardupilot.org/copter/docs/common-compassless.html> |
| BATCH | "IMU batch sampling": <https://ardupilot.org/copter/docs/common-imu-batchsampling.html> |
| NOTCH | "Harmonic notch filters": <https://ardupilot.org/copter/docs/common-imu-notch-filtering.html> |
| Contract | `v2/docs/DRONE_CONTRACTS_D0.md` (clause or decision ID) |
| Brief | `v2/docs/PHASE_E1_BRIEF.md` |

### 3.1 Frame and motor outputs

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `FRAME_CLASS` | 1 | Quad. Default | Contract V-F1; PARAM |
| `FRAME_TYPE` | 1 | X. Motor order per ArduPilot X. CHECK 9 | Contract [S12], V-F6; MOTORS |
| `SERVO1_FUNCTION` | 33 | Output 1 = motor 1 (front right, counter-clockwise). Default | MOTORS; PARAM |
| `SERVO2_FUNCTION` | 34 | Output 2 = motor 2 (rear left, counter-clockwise). Default | MOTORS; PARAM |
| `SERVO3_FUNCTION` | 35 | Output 3 = motor 3 (front left, clockwise). Default | MOTORS; PARAM |
| `SERVO4_FUNCTION` | 36 | Output 4 = motor 4 (rear right, clockwise). Default | MOTORS; PARAM |

### 3.2 Serial ports

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `SERIAL1_PROTOCOL` | 2 | Companion link is MAVLink2 on UART7. Default | Brief §2; Contract [F1]; BOARD |
| `SERIAL1_BAUD` | 921 | 921600 baud | Brief §2 |
| `SERIAL1_OPTIONS` | 0 | No inversion, no swap. Default | PARAM |
| `BRD_SER1_RTSCTS` | 0 | No flow control: 3-wire link. The default (2) detects flow control at startup; 0 removes that step. CHECK 4 | PARAM; BOARD |
| `SERIAL3_PROTOCOL` | 5 | GPS on USART2, the board's GPS1 port. Default. CHECK 3 | BOARD; HWDEF |
| `SERIAL3_BAUD` | 230 | 230400 baud. Default. The GPS driver finds the baud rate automatically | PARAM |
| `BRD_ALT_CONFIG` | 1 | Makes pad RX6 a UART input. CRSF needs a full UART. CHECK 2 | BOARD; HWDEF |
| `SERIAL7_PROTOCOL` | 23 | RC input (CRSF) on USART6. CHECK 2 | BOARD; CRSF |
| `SERIAL7_OPTIONS` | 0 | CRSF on TX6 and RX6 needs no option. Default | BOARD |

The stream rates of the companion port (`MAV2_*`) are not set. The
companion asks for each message with `MAV_CMD_SET_MESSAGE_INTERVAL`
(contract [F2]).

### 3.3 Radio: ExpressLRS (CRSF), channels and switches

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `RC_PROTOCOLS` | 512 | CRSF only (bit 9). The FC cannot detect a different protocol by mistake | PARAM |
| `RC_OPTIONS` | 8738 | Bit 1 (2): "Ignore MAVLink Overrides". The FC uses no value of an `RC_CHANNELS_OVERRIDE` or a `MANUAL_CONTROL`, from any system ID, so the Cubie cannot hold channel 7 low or channel 5 high against the radio (section 12.5, row 29). The radio is the only stick and switch input. Cost: no gamepad or joystick through a ground station. Bit 5 (32): throttle must be at zero to arm (default). Bit 9 (512): no CRSF mode/rate message for ExpressLRS. Bit 13 (8192): 420 kbaud for ExpressLRS. Lint rule R23 holds this value exactly: bit 0 would make the FC ignore the receiver (no stage of the emergency stop would act), and bit 7 lets a switch be reversed. Before B-D14 the value was 8736. The option for a controller through a ground station is 8736 (no bit 1); it is not in the file, and it needs a change of R23 and a rule for `RC_OVERRIDE_TIME` | CRSF; PARAM; Contract B-D14, B-F86, B-F90 |
| `RSSI_TYPE` | 3 | Signal strength comes from the receiver protocol | CRSF |
| `RCMAP_ROLL` | 1 | Channel order AETR. Default. CHECK 5 | PARAM |
| `RCMAP_PITCH` | 2 | As above | PARAM |
| `RCMAP_THROTTLE` | 3 | As above | PARAM |
| `RCMAP_YAW` | 4 | As above | PARAM |
| `FLTMODE_CH` | 6 | Mode switch on channel 6. ExpressLRS sends channel 5 as 2 positions only | ELRS; Brief 3.11 |
| `FLTMODE1` | 2 | ALT_HOLD. Switch low, 1000 us (slot 1: 1230 us and below) | Contract E1-D16; MODES |
| `FLTMODE2` | 2 | ALT_HOLD (slot 2: 1231 to 1360 us) | Contract E1-D16 |
| `FLTMODE3` | 2 | ALT_HOLD (slot 3: 1361 to 1490 us) | Contract E1-D16 |
| `FLTMODE4` | 4 | GUIDED. Switch centre, 1500 us (slot 4: 1491 to 1620 us). GUIDED is on this slot only, because the move into GUIDED is the launch gate | Contract E1-D4, T03 |
| `FLTMODE5` | 6 | RTL (slot 5: 1621 to 1749 us). A value between centre and high must not be GUIDED | Contract V-D13 |
| `FLTMODE6` | 6 | RTL. Switch high, 2000 us (slot 6: 1750 us and above). The hard abort | Contract [M11], V-D13 |
| `FLTMODE_GCSBLOCK` | 16 | Bit 4: GUIDED. A MAVLink mode command cannot select GUIDED, from the Cubie's system ID or from a ground station: the FC says `Mode change to Guided failed: GCS entry disabled (FLTMODE_GCSBLOCK)`. The mode switch still selects GUIDED (T03), and a failsafe is not blocked. RTL and LAND have no bit, so the mission's exit requests pass ([M10]). The bit number is the place of the mode in the firmware's list, not the mode number (4.7.0 source, `Copter::gcs_mode_enabled`). Lint rule R26 holds 16 exactly: only GUIDED is decided. What the other bits could add is in contract B-F91 and section 12.5, row 28. Firmware default 0 | Contract B-D15, B-F91; PARAM |
| `RC5_OPTION` | 165 | Arm / Emergency Motor Stop on the arm switch. It is stage 2 of the emergency stop. High arms in a pilot mode. Low stops the motors in any mode. Channel 5 is the ExpressLRS arm channel. CHECK 11. Section 12 | Contract B-D10, B-D12, B-F46; AUX; ELRS |
| `RC6_OPTION` | 0 | The mode channel must have no other function. Default | AUX |
| `RC7_OPTION` | 18 | LAND Mode. It is stage 1 of the emergency stop: high makes the vehicle land where it is, from any mode. A move away from high puts the FC back in the mode of the mode switch. Before B-D12 it was 0, and before B-D10 it was 31 (Motor Emergency Stop). Options 31 and 165 share one stop flag in the FC, so 31 must not be on any channel. CHECK 11. Section 12 | Contract B-D12, B-F65, B-F46; AUX |
| `RC8_OPTION` | 0 | Approve channel: a plain channel. The companion reads it from `RC_CHANNELS`. Default | Contract [F7], §9 |
| `ARMING_RUDDER` | 2 | The yaw stick still arms and disarms. Default. With the arm switch low the FC refuses a yaw-stick arm (section 12) | PARAM |
| `DISARM_DELAY` | 10 | Seconds on the ground with low throttle before the FC disarms by itself. Default. When the emergency stop is active, the delay is half of this value: 5 s. Range 0 to 127. With 0 the FC never disarms by itself | Contract B-D10, B-F46; PARAM |
| `PILOT_THR_BHV` | 0 | Throttle stick options. Default. Bit 1 (value 2) must stay off: with it, a high throttle stick cancels a landing, and stage 1 with it. Bit 0 (a throttle stick with a spring) is free for the owner | Contract B-D12, B-F72; PARAM |

Notes:

- STABILIZE is the fallback for the low position (E1-D16). To use it, set
  `FLTMODE1`, `FLTMODE2` and `FLTMODE3` to 0.
- The FC refuses GUIDED and RTL when it has no position. On the bench
  without a GPS fix, the mode stays the same when you move the switch to
  centre or high.
- `GUID_OPTIONS` 0 means that the transmitter cannot arm in GUIDED. Only
  the companion can (contract [M12]), and its setpoint gate is locked on the
  real FC (B-D1).
- Emergency stop, two stages: channel 7 high makes the vehicle land
  (stage 1). The arm switch (channel 5) low stops the motors in any mode
  (stage 2). Section 12 has the behaviour, the pilot's procedure, the
  failure matrix and the bench check. Lint rules R07, R08, R21 and R22 hold
  these lines.
- The Cubie's side cannot block either stage by RC override (`RC_OPTIONS`
  bit 1, B-D14, rule R23), and it cannot end a stage 1 landing with a
  GUIDED mode command (`FLTMODE_GCSBLOCK` 16, B-D15, rule R26). A mode
  command to RTL or to another mode still ends a landing (section 12.5,
  rows 27 and 28).

### 3.4 ESC and motors

The file assumes DShot300 and no bidirectional DShot. AM32 detects the
DShot rate automatically. DShot needs no ESC calibration.

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `MOT_PWM_TYPE` | 5 | DShot300. ArduPilot prefers DShot300 with bidirectional DShot, which is the later step for the notch filter. DShot600 (6) is the alternative that ArduPilot recommends for most vehicles | DSHOT |
| `MOT_PWM_MIN` | 1000 | Default range. DShot does not use ESC end points | TUNE; DSHOT |
| `MOT_PWM_MAX` | 2000 | As above | TUNE; DSHOT |
| `MOT_SPIN_ARM` | 0.10 | Motor speed when armed and on the ground. Default. CHECK 10 | MOTRANGE |
| `MOT_SPIN_MIN` | 0.15 | Lowest motor output in flight. Default. CHECK 10 | MOTRANGE |
| `MOT_SPIN_MAX` | 0.95 | Default | TUNE |
| `MOT_THST_EXPO` | 0.49 | Thrust curve for a 5.1 in propeller: `0.15686 * ln(5.1) + 0.23693`. TUNE gives 0.55 for 5 in. The thrust is not measured (V-F6) | MPCALC; TUNE |
| `MOT_THST_HOVER` | 0.2 | Start value. The FC learns the true value in the first hover | Contract V-F6; MPCALC |
| `MOT_HOVER_LEARN` | 2 | Learn the hover throttle and save it. Default | PARAM; Contract V-F6 |
| `MOT_BAT_VOLT_MAX` | 25.2 | 6 cells at 4.2 V | TUNE |
| `MOT_BAT_VOLT_MIN` | 19.8 | 6 cells at 3.3 V | TUNE |

If bidirectional DShot is necessary later (RPM for the notch filter):

1. Flash `MatekH743-bdshot`. Read the warning on BOARD first: this firmware
   changes the RX6 pin and the buzzer. The buzzer then makes simple beeps
   only, not tunes. That is a problem for the contract [F8] state tones.
2. Set `SERVO_DSHOT_ESC` 1 (AM32), `SERVO_BLH_BDMASK` 15 (outputs 1 to 4)
   and `SERVO_BLH_POLES` 14 (count the magnets of the V2207 to make sure).
3. Enable bidirectional DShot in the AM32 configuration tool.

These three parameters are not in the file. The `MatekH743` firmware has no
bidirectional DShot outputs (BOARD), so they have no use there.

### 3.5 Battery monitor and battery failsafe

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `BATT_MONITOR` | 4 | Analog voltage and current. Board default. CHECK 8 | BOARD; HWDEF |
| `BATT_VOLT_PIN` | 10 | Board default | BOARD; HWDEF |
| `BATT_CURR_PIN` | 11 | Board default | BOARD; HWDEF |
| `BATT_VOLT_MULT` | 11.0 | Firmware default for this board. BOARD lists 10.5. CHECK 7 | HWDEF; BOARD |
| `BATT_AMP_PERVLT` | 40.0 | Board default. Not a value for this ESC. CHECK 8 | HWDEF; BOARD |
| `BATT_CAPACITY` | 1300 | 1300 mAh pack | Contract V-F6 |
| `BATT_ARM_VOLT` | 22.1 | No arming below 22.1 V: `(6 - 1) * 0.1 + 3.6 * 6` | MPCALC |
| `BATT_LOW_VOLT` | 21.6 | Low failsafe at 3.6 V for each cell | MPCALC; FS-BATT |
| `BATT_CRT_VOLT` | 21.0 | Critical failsafe at 3.5 V for each cell | MPCALC; FS-BATT |
| `BATT_LOW_MAH` | 260 | Low failsafe at 20 % left. The mission returns earlier, at 30 % (contract §9 `battery_floor_pct`) | FS-BATT; Contract T17 |
| `BATT_CRT_MAH` | 130 | Critical failsafe at 10 % left | FS-BATT |
| `BATT_LOW_TIMER` | 10 | The voltage must stay low for 10 s. Default | FS-BATT |
| `BATT_FS_VOLTSRC` | 0 | Raw voltage. Default | PARAM |
| `BATT_FS_LOW_ACT` | 2 | Low: RTL | MPCALC; Contract V-D13 |
| `BATT_FS_CRT_ACT` | 1 | Critical: Land | MPCALC |

### 3.6 Radio, companion-loss and EKF failsafes

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `FS_THR_ENABLE` | 1 | Radio loss: RTL always. Default, and the value in the SITL tests. With no position the FC lands | Contract V-D13, T20; FS-RC |
| `FS_THR_VALUE` | 975 | Default. CRSF reports a lost link itself. The calibrated throttle minimum must stay above this value | FS-RC |
| `RC_FS_TIMEOUT` | 1.0 | Radio failsafe 1 s after the last RC frame. Default | PARAM |
| `FS_GCS_ENABLE` | 1 | Companion loss: RTL. This is ArduCopter's ground-station failsafe; `MAV_GCS_SYSID` makes it watch the companion. Values: 0 off, 1 RTL, 5 Land. Section 11 | Contract B-D5, V-D13; FS-GCS; PARAM |
| `FS_GCS_TIMEOUT` | 3 | Seconds without a heartbeat before the failsafe. Range 2 to 120, default 5. The companion sends 1 Hz, so one lost heartbeat (a 2 s gap) does not trigger. 3 s is also `GUID_TIMEOUT`: the FC acts at the moment a dead companion's last setpoint ends | Contract B-D5, B-F32; PARAM |
| `MAV_GCS_SYSID` | 1 | The MAVLink system ID that the failsafe watches. The companion sends its `HEARTBEAT` as system 1, component 191 (the vehicle's own system ID). The default is 255, a ground station's ID. Range 1 to 255. Old name: `SYSID_MYGCS` | Contract B-D5, B-F3, B-F32; PARAM |
| `MAV_GCS_SYSID_HI` | 0 | Below `MAV_GCS_SYSID`, so the FC watches one ID only, not a range. Default | Contract B-F32; PARAM |
| `FS_OPTIONS` | 24 | Bits 3 and 4. Bit 4 (16): the companion-loss failsafe changes nothing in a pilot mode (ALT_HOLD). Bit 3 (8): a vehicle that is landing continues to land when a radio, companion-loss or battery failsafe starts; without it the FC changes a stage 1 landing into RTL (section 12.5). The firmware default is 16. Bits 0 to 2 stay off: no failsafe continues in AUTO or GUIDED | Contract B-D5, B-D12, B-F34, B-F67, T20; PARAM |
| `FS_EKF_ACTION` | 1 | Bad position estimate: land, in modes that need position. Default | FS-EKF |
| `FS_EKF_THRESH` | 0.8 | Default | FS-EKF |
| `FS_CRASH_CHECK` | 1 | Disarm after a crash. Default. A tether string can stop a propeller (V-D14) | CRASH; Contract V-D14 |

An FC failsafe changes the mode. The mission sees a mode that is not GUIDED
and goes to `ABORT` (T20). The companion does not change the mode back
([M10]).

With `MAV_GCS_SYSID` 1 the FC takes `RC_CHANNELS_OVERRIDE` and
`MANUAL_CONTROL` only from system 1. With `RC_OPTIONS` bit 1 (B-D14) it then
uses none of their channel values, from any system: a ground station
(system 255) and the companion cannot override RC channels. A message from
system 1 still counts as a sign of life for the companion-loss failsafe
(section 11.1). The companion never sends an override ([F7]). Do not
set `MAV_OPTIONS` bit 0: the FC would then refuse all MAVLink from Mission
Planner. `check_params.py lint` refuses `MAV_OPTIONS` in the file.

### 3.7 Fence

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `FENCE_ENABLE` | 1 | Fence on. With the fence on, the FC needs a GPS position to arm | FENCE |
| `FENCE_TYPE` | 3 | Maximum altitude and circle around home (bits 0 and 1). No polygon | FENCE; PARAM |
| `FENCE_ACTION` | 1 | RTL, or Land if RTL is not possible. Default | FENCE; Contract V-D13 |
| `FENCE_RADIUS` | 80 | The mission returns at 60 m (`geofence_radius_m`). The FC fence is the second barrier, 20 m farther | Contract §9, T17 |
| `FENCE_ALT_MAX` | 50 | 50 m above home. Room for RTL at 15 m and for a balloon above the 10 m search altitude | Contract §9 (`search_alt`), E2-D6 |
| `FENCE_MARGIN` | 2 | Default | PARAM |
| `FENCE_OPTIONS` | 0 | Default. Bit 0 must stay off: with it the FC refuses each mode change after a fence action until the breach is cleared, and stage 1 of the emergency stop is such a mode change (section 12.5, rows 68 and 69). The line is in the file so that an old value on the FC cannot stay. Lint rule R24 | Contract B-D12, B-F86; PARAM |

### 3.8 RTL and LAND

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `RTL_ALT_M` | 15 | Return at 15 m or higher. Default. Make sure that this is above the trees at the site | RTL |
| `RTL_CLIMB_MIN_M` | 0 | Default | RTL |
| `RTL_SPEED_MS` | 5 | Return at 5 m/s. From the fence at 80 m this is 16 s | RTL; PARAM |
| `RTL_LOIT_TIME` | 5000 | Wait 5 s above home before the descent. Default | RTL |
| `RTL_ALT_FINAL_M` | 0 | Land at the end of RTL. Default | RTL |
| `LAND_SPD_MS` | 0.5 | Last part of the descent at 0.5 m/s. Default. The vehicle is top-heavy, so do not increase it | LAND |

### 3.9 GUIDED mode

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `GUID_TIMEOUT` | 3 | Default, and the value in the SITL tests. With no new setpoint for 3 s the vehicle stops | Contract E1-F21, E2-F1; GUIDED |
| `GUID_OPTIONS` | 0 | Default. The transmitter cannot arm in GUIDED. The pilot's yaw stick is not ignored | Contract E1-D4, [M12]; PARAM |

### 3.10 Arming checks

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `ARMING_SKIPCHK` | 0 | Skip no check. Default | PREARM |

### 3.11 Compass and EKF sources

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `COMPASS_ENABLE` | 1 | Default | COMPASS |
| `COMPASS_USE` | 1 | Use the compass for yaw. Default | COMPASS |
| `COMPASS_EXTERNAL` | 1 | The compass is on a cable. The board has no internal compass | HWDEF; PARAM |
| `COMPASS_ORIENT` | 0 | Placeholder. CHECK 6 | COMPASS |
| `COMPASS_AUTO_ROT` | 2 | The calibration finds the orientation and writes it. Board default | HWDEF; PARAM |
| `COMPASS_AUTODEC` | 1 | Declination from the GPS position. Default | PARAM |
| `COMPASS_LEARN` | 0 | No automatic offset learning. Default | PARAM |
| `EK3_SRC1_POSXY` | 3 | GPS. Default | EKFSRC |
| `EK3_SRC1_VELXY` | 3 | GPS. Default | EKFSRC |
| `EK3_SRC1_POSZ` | 1 | Barometer. Default | EKFSRC |
| `EK3_SRC1_VELZ` | 3 | GPS. Default | EKFSRC |
| `EK3_SRC1_YAW` | 1 | Compass. Default | EKFSRC |
| `EK3_GSF_RUN_MASK` | 3 | Both EKF cores run the GSF yaw estimator (GPS and IMU, no compass). Default | PARAM; NOCOMPASS |
| `EK3_GSF_USE_MASK` | 3 | Both EKF cores can reset yaw from the GSF estimate when the compass yaw is bad. This is the fallback. Default | PARAM; NOCOMPASS |

If the compass is bad on this airframe (it is near the battery leads), the
alternative is flight with no compass: `EK3_SRC1_YAW` 8 and `COMPASS_USE` 0
(NOCOMPASS). That is a decision for the owner after the first logs.

### 3.12 GPS

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `GPS1_TYPE` | 2 | u-blox. The default (1, automatic) also works | PARAM |
| `GPS1_GNSS_MODE` | 0 | Keep the constellations that the NEO-M9N has configured. Default | PARAM |
| `GPS_AUTO_CONFIG` | 1 | ArduPilot configures the receiver (rate, messages). Default | PARAM |

### 3.13 Start tune

These values are the start values that ArduPilot recommends for the
propeller size. They are not a tuning result. The PID gains stay at the
firmware defaults.

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `INS_GYRO_FILTER` | 74 | `289.22 * 5.1^-0.838` = 73.8 Hz. TUNE gives 80 Hz for 5 in | MPCALC; TUNE |
| `INS_ACCEL_FILTER` | 10 | 10 Hz | TUNE; MPCALC |
| `ATC_RAT_RLL_FLTD` | 37 | `INS_GYRO_FILTER` / 2 | TUNE; MPCALC |
| `ATC_RAT_RLL_FLTT` | 37 | As above | TUNE; MPCALC |
| `ATC_RAT_PIT_FLTD` | 37 | As above | TUNE; MPCALC |
| `ATC_RAT_PIT_FLTT` | 37 | As above | TUNE; MPCALC |
| `ATC_RAT_YAW_FLTT` | 37 | As above | TUNE; MPCALC |
| `ATC_ACC_R_MAX` | 1674 | deg/s². MPCALC polynomial for 5.1 in (167 400 centideg/s²). TUNE has no value for 5 in. The default is 1100 | MPCALC |
| `ATC_ACC_P_MAX` | 1674 | As above | MPCALC |
| `ATC_ACC_Y_MAX` | 314 | deg/s². `-900 * 5.1 + 36000` = 31 400 centideg/s². The default is 270 | MPCALC |
| `ATC_THR_MIX_MAN` | 0.1 | Start value. Default. MPCALC says: set 0.5 after the first flight | MPCALC |
| `ATC_ANGLE_MAX` | 30 | 30 degrees maximum lean. Default. V-D7 lets the owner change it later | Contract V-D7; PARAM |
| `PSC_D_ACC_P` | 0.02 | 0.1 times `MOT_THST_HOVER` (0.2). The default (0.05) is for a hover throttle of 0.5. Set it again from the learned hover throttle | MPCALC |
| `PSC_D_ACC_I` | 0.04 | 0.2 times `MOT_THST_HOVER` (0.2). The default is 0.1. Set it again from the learned hover throttle | MPCALC |

### 3.14 Speed limits for the first flights

The owner increases these when the vehicle is tuned.

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `PILOT_SPD_UP` | 1.5 | Pilot climb limit in ALT_HOLD, m/s. The default is 2.5 | PARAM |
| `PILOT_SPD_DN` | 1.0 | Pilot descent limit, m/s. The default (0) uses `PILOT_SPD_UP` | PARAM |
| `LOIT_SPEED_MS` | 5 | Position-hold speed limit, m/s. The default is 12.5 | PARAM |
| `WP_SPD` | 5 | Horizontal speed of the waypoint controller, m/s (position targets; RTL when `RTL_SPEED_MS` is 0). The default is 10 | PARAM |
| `WP_SPD_UP` | 1.5 | Climb speed of the waypoint controller, m/s. The default is 2.5 | PARAM |
| `WP_SPD_DN` | 1.0 | Descent speed of the waypoint controller, m/s, and the first part of a landing (`LAND_SPD_HIGH_MS` is 0). The default is 1.5 | PARAM; LAND |
| `WP_ACC` | 2.5 | Horizontal acceleration of the waypoint controller, m/s². Default | PARAM |

**These do not limit GUIDED velocity setpoints.** In the SITL flight of
section 10, an 8 m/s setpoint gave 8.1 m/s with `WP_SPD` 5, and 2 m/s
vertical setpoints gave 2.1 m/s with `WP_SPD_UP` 1.5 and `WP_SPD_DN` 1.0.
The companion's own limits (contract [F6]: 5.0 m/s horizontal, 2.0 m/s
vertical) are the only limit on a commanded velocity. `ATC_ANGLE_MAX` limits
the lean angle.

### 3.15 Logging

| Parameter | Value | Why | Source |
| --- | --- | --- | --- |
| `LOG_BACKEND_TYPE` | 1 | Log to the SD card. Default | PARAM |
| `LOG_BITMASK` | 180223 | The default (180222) plus bit 0, fast attitude. The default has PID logging (bit 12) | PARAM |
| `LOG_DISARMED` | 0 | Log only when armed. Default | PARAM |
| `INS_LOG_BAT_MASK` | 1 | Batch-sample the first IMU, for the vibration spectrum | BATCH |
| `INS_LOG_BAT_OPT` | 4 | Sample before and after the filters | BATCH |
| `INS_HNTCH_ENABLE` | 0 | The harmonic notch stays off. Section 8 | NOTCH |

## 4. Not set here on purpose

The file does not hold these. Each one is a result of work on the real
vehicle, or it belongs to a different owner.

- **Accelerometer and level calibration** (`INS_ACC*OFFS`, `INS_ACC*SCAL`,
  `AHRS_TRIM_*`).
- **Compass calibration** (`COMPASS_OFS*`, `COMPASS_DIA*`, `COMPASS_ODI*`,
  `COMPASS_DEV_ID*`, `COMPASS_MOT*`) and the declination.
- **Radio calibration** (`RCn_MIN`, `RCn_MAX`, `RCn_TRIM`, `RCn_REVERSED`).
- **PID tuning results** (`ATC_RAT_*_P`, `_I`, `_D`, `ATC_ANG_*_P`). They
  stay at the firmware defaults until a manual tune or AutoTune.
- **The harmonic notch filter** (`INS_HNTCH_*`, except `ENABLE` 0).
- **The learned hover throttle.** `MOT_THST_HOVER` 0.2 is a start value.
- **Bidirectional DShot and ESC telemetry** (`SERVO_DSHOT_ESC`,
  `SERVO_BLH_*`). Section 3.4.
- **MAVLink stream rates** (`MAV2_*`). The companion asks for its messages.
- **`ATC_RAT_YAW_FLTE`.** TUNE gives 2 Hz. The firmware default is 2.5 Hz.
  The parameter metadata gives a range of 5 to 50. The file does not set a
  value that is out of the documented range, so the default stays.
- **`PSC_JERK_NE`.** It stays at the default (5 m/s³). E2-F1 names it as a
  source of lag for acceleration setpoints. That is E2b work.
- **Motor direction.** The AM32 configuration tool holds it.
- **Simulator values** (`SIM_*`) and site values.

`check_params.py lint` fails if one of the calibration, tuning or simulator
names is in the file.

## 5. Differences from the SITL defaults

The software was tested against the pinned SITL (ArduCopter 4.7.0,
`copter.parm`, the harness defaults). The baseline agrees with it on the
values the mission depends on: `FRAME_CLASS` 1, `FRAME_TYPE` 1 (cone
frame), `FS_THR_ENABLE` 1, `GUID_TIMEOUT` 3, `GUID_OPTIONS` 0,
`ATC_ANGLE_MAX` 30, `WP_ACC` 2.5, `RTL_ALT_M` 15, and the 6S limits
`MOT_BAT_VOLT_MAX` 25.2 and `MOT_BAT_VOLT_MIN` 19.8.

It differs on purpose here:

| Item | SITL | Baseline | Why |
| --- | --- | --- | --- |
| Mode channel | 5 | 6 | ExpressLRS sends channel 5 as 2 positions. The mission reads the mode from `HEARTBEAT`, not the channel |
| Low switch position | STABILIZE (harness) | ALT_HOLD | E1-D16 says so for both |
| `FLTMODE5` (1621 to 1749 us) | GUIDED (harness) | RTL | Only the centre slot is GUIDED |
| `WP_SPD` | 10 m/s | 5 m/s | First-flight limit for position targets and RTL. It does not limit velocity setpoints (section 3.14) |
| `WP_SPD_UP`, `WP_SPD_DN` | 2.5, 1.5 m/s | 1.5, 1.0 m/s | First-flight limit for RTL and landing. The effect on the time of a GUIDED takeoff to 10 m was not measured |
| Fence | Off (radius 150 m) | On, 80 m, 50 m high | The FC fence is not in the SITL tests |
| Battery failsafes | Off | On | Not in the SITL tests |
| `FS_GCS_ENABLE`, `FS_GCS_TIMEOUT` | 0, 5 s | 1, 3 s | Companion loss gives RTL (B-D5). In SITL mode the companion sends no heartbeat, so the harness never starts this failsafe (section 11) |
| `MAV_GCS_SYSID` | 255 | 1 | The FC watches the companion. With 1, the FC ignores the harness's RC override of the mode switch, which comes from system 255 (section 11) |
| `MOT_THST_EXPO` | 0.65 | 0.49 | The SITL frame file models 0.65. The real thrust curve is not measured |
| `MOT_THST_HOVER` | 0.21 (learned in SITL) | 0.2 | Start value; the FC learns it |
| `PSC_D_ACC_P`, `PSC_D_ACC_I` | 0.05, 0.1 | 0.02, 0.04 | Low hover throttle |
| Filters, `ATC_ACC_*` | defaults (20 Hz, 1100) | 74 Hz, 37 Hz, 1674 | 5.1 in start tune |
| `MAV2_EXTRA1` | 10 | not set | SITL needs it for the [F1] (b) proof only |
| Arm switch | None. The harness pilot uses channel 5 as the mode switch | `RC5_OPTION` 165 on channel 5 | Stage 2 of the emergency stop (B-D10). The FC refuses the mission's arm while the stop is active. The committed harness cannot fly with this line (section 12.6) |
| `RC7_OPTION` | 7 (`copter.parm`) | 18 | Stage 1 of the emergency stop: LAND (B-D12) |
| `FS_OPTIONS` | 16 | 24 | A landing continues through a failsafe (B-D12) |
| `RC_OPTIONS` | 32 (firmware default) | 8738 | The FC ignores RC overrides (B-D14). The committed harness plays the radio by RC override, so with this line its pilot moves nothing. A gate run with the baseline needs the radio on SITL's RC input port (section 12.6) |
| `FLTMODE_GCSBLOCK` | 0 | 16 | MAVLink cannot select GUIDED (B-D15). The harness and the gate select GUIDED with the RC mode channel; some SITL tests select it with a MAVLink command (`PilotLink.set_mode`) and do not load this line |

Before the first autonomous flight, do one of these: run the SITL gate with
this file as a defaults file, or set the limits back to the tested values.

A SITL flight with the flight part of the baseline was done on 2026-11-27.
The numbers are in section 10.

## 6. How to load the file and compare

Use Mission Planner. The file is in the Mission Planner `NAME,VALUE` format.
MAVProxy also reads it (`param load`). QGroundControl: the current source
(branch `master`, read on 2026-11-27) reads this 2-column format and shows a
comparison before it writes. Older QGroundControl releases read only their
own 5-column format and skip every line of this file. Neither was tried
here. With QGroundControl, continue only if the comparison shows the
parameters of this file.

The file holds 133 of about 1300 parameters. A parameter that is not in the
file stays as it is on the FC. Thus start from a clean FC.

1. Connect the FC with USB. No battery.
2. Save the FC's parameters first: CONFIG, Full Parameter List, "Save to
   file". Keep this file. It is the way back.
3. On a used FC, reset to the defaults: "Reset to Default", then reboot.
   Do this before the calibrations, because it erases them.
4. Compare: "Compare Params", then select `skyweave_cone_x.param`. Mission
   Planner shows each parameter that differs, with the FC value and the
   file value.
5. Read the list. Each line must be a value from section 3. Tick the lines
   to change, then "Continue".
6. "Write Params". Then reboot the FC.
7. Do steps 4 to 6 again. Some parameters appear only after a reboot (for
   example `BATT_*` after `BATT_MONITOR`, and the `SERIAL7` change after
   `BRD_ALT_CONFIG`). Stop when the comparison shows no difference.
8. If Mission Planner says that a parameter does not exist, stop and find
   the cause. The usual cause is a different firmware version or target.

To check the file without an FC:

```bash
python3 v2/deploy/fc/check_params.py lint
python3 v2/deploy/fc/check_params.py meta --download
```

To compare the FC with the file after step 7, without the ground station
(contract finding B-F96):

```bash
cd v2
uv run --no-project --with pymavlink==2.4.50 --with pyserial \
  python deploy/fc/check_params.py fc --connect <device> \
  --dump ../_local/bench/<date>/fc-params.param
```

- `<device>` is the FC's USB serial device, or a pymavlink string such as
  `tcp:<host>:<port>`. Close the ground station's connection on that port
  first.
- The check only reads. It sends a ground-station heartbeat (system 255)
  and the two parameter read requests. It never sends `PARAM_SET` or a
  command. It is not fc_link, and it does not load the file: steps 4 to 6
  stay the way to load it.
- It prints each line that differs (file value, FC value), each line that
  is not on the FC, and the firmware banner. It writes the whole table to
  `--dump`. Exit 0: every line is equal. 1: a line differs. 3: a line is
  not on the FC.
- It ran against the pinned SITL only, never against a real FC.

## 7. Bench sequence

The rule for the bench (contract B-D1): **propellers off, and no power to
the motors**, until step 9. Step 9 is optional, and the owner decides it.

1. **Propellers off.** Remove all four. Keep them off for the full
   sequence.
2. **Flash.** Flash ArduCopter 4.7.x for `MatekH743`
   (<https://firmware.ardupilot.org/Copter/stable-4.7.0/MatekH743/>). Use
   the file `arducopter_with_bl.hex` for the first flash in DFU mode. Use
   `arducopter.apj` for an update. Then do check 1 of section 2.
3. **Load the file.** Do section 6. Power is from USB only.
4. **Do the checks of section 2** that need no battery: 2, 3, 4, 5, 11, 12.
5. **Calibrations.** Accelerometer (6 positions) and level. Then the
   compass calibration, away from steel and from the bench power supply.
   Then read `COMPASS_ORIENT` (check 6). Then the radio calibration.
6. **Receiver and switch check.** On the Radio Calibration screen:
   - All four sticks move the correct bars in the correct direction.
   - Channel 6 shows about 1000, 1500 and 2000 us. The flight mode shows
     ALT_HOLD at low. With a GPS fix it shows GUIDED at centre and RTL at
     high. With no fix the FC refuses those two modes.
   - Channel 5 shows about 1000 us with the arm switch at "disarmed" and
     about 2000 us at "armed". Leave it at "disarmed".
   - Channel 7 shows about 1000 us. It goes to about 2000 us at the first
     press of the emergency-stop button, and it stays there.
   - Channel 8 goes above 1700 us when the approve switch is on
     (`approve_pwm_high`, contract §9).
   - Set the transmitter to off. Mission Planner must show that the RC
     link is lost. Set it to on again.
7. **Battery voltage check.** This step connects the battery, so the ESC
   has power. Make sure again that the propellers are off. Do check 7. If
   the owner does not want power on the ESC now, do this check later.
8. **Companion link check.** Start the companion in its bench mode
   (`real_fc`, contract [F1] (c), B-D1) on UART7 at 921600 baud. The
   companion must show the FC link up and a fresh attitude. Turn the
   vehicle by hand and make sure that the attitude follows. Ask for a tone
   ([F8]): this needs a buzzer on the FC. After each FC reboot, start the
   companion again (section 9, point 3). Then do the companion-loss check
   of section 11.3.
9. **Motor test. Only with the propellers off. Only when the owner chooses
   to power the motors.** In Mission Planner: SETUP, Optional Hardware,
   Motor Test. Start with a low throttle percent. Motor A is the front
   right motor. The test then goes clockwise, seen from above: B rear
   right, C rear left, D front left. If a different motor turns, the order
   is wrong: do check 9. Then check each spin direction against the QUAD X
   picture on the MOTORS page. Then find the lowest percent at which all
   four motors turn reliably, and set `MOT_SPIN_ARM` and `MOT_SPIN_MIN`
   (check 10). Then do the emergency stop check of section 12.7.
10. **Record.** Save the FC's parameters to a file again. Record each
    value that changed, so that the baseline can be updated with a recorded
    reason. A value from the bench stays Provisional until a recorded
    result exists.

## 8. Later steps (not bench work)

- **First hover.** ArduPilot's tuning guide does the first flight in
  STABILIZE (section 3.3 gives the fallback setting). After a hover of
  30 s in calm air, read the learned `MOT_THST_HOVER`. Set `PSC_D_ACC_P`
  to 0.1 times it and `PSC_D_ACC_I` to 0.2 times it. Set `ATC_THR_MIX_MAN`
  to 0.5.
- **RTL as the failsafe action.** RTL needs a good compass and GPS. Before
  the first good position-hold or RTL test, the owner can decide to use
  Land for the failsafes (`FS_THR_ENABLE` 3, `BATT_FS_LOW_ACT` 1,
  `FENCE_ACTION` 2). The contract value is RTL (V-D13), so the file
  holds RTL.
- **Harmonic notch.** Do not enable it blind. Fly one flight with the
  batch logging in this file. Look at the spectrum (Mission Planner FFT, or
  the Filter Review tool that NOTCH names). Then set the notch from the
  log. ArduPilot says that ESC RPM (bidirectional DShot, section 3.4) is the
  best frequency source, and the throttle-based notch is the next best.
- **PID tune.** Manual tune or AutoTune, after the notch.
- **Compass interference from motor current.** If the logs show it, do the
  `COMPASS_MOT` calibration or use the no-compass alternative.

## 9. Open points for the owner

1. **Hover throttle.** V-F6 gives thrust-to-weight 8 to 10. Then the hover
   thrust is 0.10 to 0.125 in ArduPilot's units, at or below the
   `MOT_THST_HOVER` minimum (0.125). ALT_HOLD can then be too sensitive.
   The first hover gives the answer (`harness/frames/README.md` has the
   same finding).
2. **Battery percent.** It is wrong until the current scale is calibrated
   (check 8). The mission's battery floor (T17) uses it.
3. **FC reboot and the companion.** The companion's message requests are
   not saved in the FC. After an FC reboot the FC sends only its heartbeat
   until the companion asks again. On the bench, start the companion again
   after each FC reboot. An alternative is to set the `MAV2_*` stream rates
   in this file.
4. **Companion loss in GUIDED.** Decided on 2026-11-28 (contract B-D5):
   the FC goes to RTL 3 s after the companion's last heartbeat. Section 11
   has the behaviour, the SITL results and the open points: a companion
   that starts again in less than 3 s (closed by contract B-D9, section
   11.6), a companion that stopped before the pilot selected GUIDED, and a
   vehicle in LAND.
5. **`GUID_TIMEOUT`.** 3 s is the tested value. At 2.5 m/s the vehicle
   moves 7.5 m in that time (E1-F21). A shorter value is possible after a
   SITL run.
6. **No FC speed limit on velocity setpoints.** Section 3.14. The FC flies
   the velocity that the companion sends. Only [F6] limits it.
7. **Emergency stop in two stages.** Contracts B-D12 and B-D10. The owner
   chose the two stages (land first, motor stop second) and one button
   pressed two times. Every channel and value is Provisional, and his yes
   to the build is still open. Section 12 has the behaviour, what the FC
   needs from the transmitter, the pilot's procedure, the failure matrix,
   the SITL results and the open points (12.9).

## 10. Validation

`check_params.py` has four checks. Three of them do not talk to an FC. The
fourth, `fc`, reads a real FC and writes nothing to it (section 6, B-F96).

| Check | What it proves | Needs |
| --- | --- | --- |
| `lint` | The file parses, has no duplicate, holds the 26 project rules R01 to R26 (each names its contract clause), and has no calibration, tuning or simulator name | Python 3.10, nothing else |
| `meta` | Each name is in ArduPilot's parameter metadata for Copter stable-4.7.0 (`apm.pdef.xml`), and each value is in the documented range, is a documented value, or sets only documented bits | The metadata file in `<repo>/_local/ardupilot-pdef/` (git-excluded); `--download` gets it from `autotest.ardupilot.org` |
| `sitl` | The pinned SITL starts with the file as a defaults file, and each parameter reads back with the file's value | Linux x86-64: `v2/docker/sitl/run.sh shell -c "python deploy/fc/check_params.py sitl"` |

The script is not in the pytest tiers. `meta --download` needs the network
and `sitl` needs the SITL platform.

Results on 2026-11-27 (git revision of this file's commit):

- `lint`: 127 parameters, 18 rules, 0 failed.
- `meta`, stable-4.7.0 (file SHA-256 `d0b75b4e…d1d4107`): 127 names found,
  0 failed. 53 values checked against a range, 51 against a value list, 15
  against a bit list. 8 have no documented range (name check only):
  `BATT_AMP_PERVLT`, `BATT_ARM_VOLT`, `BATT_CAPACITY`, `BATT_CRT_MAH`,
  `BATT_CRT_VOLT`, `BATT_LOW_MAH`, `BATT_LOW_VOLT`, `BATT_VOLT_MULT`.
  The same check against stable-4.7.1: 0 failed.
- `sitl`, pinned ArduCopter 4.7.0: 125 parameters read back equal, 0
  differ. 2 are not in SITL and were checked by the metadata only:
  `BRD_ALT_CONFIG`, `BRD_SER1_RTSCTS`.

Results on 2026-11-28, after the companion-loss lines (B-D5, section 11):

- `lint`: 130 parameters, 20 rules, 0 failed.
- `meta`, stable-4.7.0 (the same file hash): 130 names found, 0 failed. 56
  values checked against a range, 51 against a value list, 15 against a bit
  list, 8 by name only. The same check against stable-4.7.1: 0 failed.
- `sitl`, pinned ArduCopter 4.7.0, on a Linux x86-64 machine: 128
  parameters read back equal, 0 differ. The same 2 are not in SITL:
  `BRD_ALT_CONFIG`, `BRD_SER1_RTSCTS`. The five companion-loss lines read
  back as the file has them. SITL sent its whole table (1375 parameters).
  Contract B-F48.

Results on 2026-11-28, after the arm switch lines (B-D10, section 12):

- `lint`: 131 parameters, 20 rules, 0 failed. The file from before B-D10
  fails R07.
- `meta`, stable-4.7.0 (the same file hash, downloaded again): 131 names
  found, 0 failed. 57 values checked against a range, 51 against a value
  list, 15 against a bit list, 8 by name only. The metadata gives
  `RC5_OPTION` 165 as "Arm/Emergency Motor Stop", `RC7_OPTION` 0 as "Do
  Nothing", and `DISARM_DELAY` a range of 0 to 127 s, with half the delay
  while the emergency stop is active. The same check against
  stable-4.7.1: 0 failed.
- `sitl`, pinned ArduCopter 4.7.0: 129 parameters read back equal, 0
  differ. 2 are not in SITL: `BRD_ALT_CONFIG`, `BRD_SER1_RTSCTS`. This is
  also the read-back that was open for the companion-loss lines.

Results on 2026-11-29, after the two-stage stop lines (B-D12, section 12):

- `lint`: 132 parameters, 22 rules, 0 failed. The file from before B-D12
  fails R11, R21 and R22.
- `meta`, stable-4.7.0 (the same file hash): 132 names found, 0 failed. 57
  values checked against a range, 51 against a value list, 16 against a bit
  list, 8 by name only. The metadata gives `RC7_OPTION` 18 as "LAND Mode",
  `FS_OPTIONS` bit 3 as "Continue if landing on any failsafe" and
  `PILOT_THR_BHV` bit 1 as "High throttle cancels landing". The same check
  against stable-4.7.1: 0 failed.
- `sitl`, pinned ArduCopter 4.7.0: 130 parameters read back equal, 0
  differ. 2 are not in SITL: `BRD_ALT_CONFIG`, `BRD_SER1_RTSCTS`. SITL sent
  its whole table (1375 parameters).

Results on 2026-11-29, after the review of PR #17 (contract B-F86):

- `lint`: 133 parameters, 25 rules, 0 failed. R23 holds `RC_OPTIONS` at
  8736, R24 holds `FENCE_OPTIONS` in the file with bit 0 clear, and R25
  refuses an RC option on a channel that the channel plan does not use (1
  to 4 and 9 to 16). The files that the review saw pass now fail:
  `RC_OPTIONS` 8737, 8864 and 8740 fail R23, a file with no `FENCE_OPTIONS`
  line or with `FENCE_OPTIONS` 1 fails R24, and `RC9_OPTION` 32, 4, 46 and
  56 fail R25.
- `meta`, stable-4.7.0 (the same file hash): 133 names found, 0 failed. 57
  values checked against a range, 51 against a value list, 17 against a bit
  list, 8 by name only. The same check against stable-4.7.1: 0 failed.
- `sitl`, pinned ArduCopter 4.7.0: 131 parameters read back equal, 0
  differ. 2 are not in SITL: `BRD_ALT_CONFIG`, `BRD_SER1_RTSCTS`.

Results on 2026-11-29, after decisions B-D14 and B-D15 (contract B-F90,
B-F91):

- `lint`: 134 parameters, 26 rules, 0 failed. R23 holds `RC_OPTIONS` at
  8738; the file from before B-D14 (8736) fails it. The new rule R26 holds
  `FLTMODE_GCSBLOCK` at 16; a file with no such line fails it.
- `meta`, stable-4.7.0 (the same file hash): 134 names found, 0 failed. 57
  values checked against a range, 51 against a value list, 18 against a bit
  list, 8 by name only. The metadata gives `RC_OPTIONS` bit 1 as "Ignore
  MAVLink Overrides" and `FLTMODE_GCSBLOCK` bit 4 as "Guided" ("Mode can
  still be accessed via RC or failsafe"). It gives `RC_OVERRIDE_TIME` a
  range of 0 to 120 s, so a file line with -1 would fail `meta`. The same
  check against stable-4.7.1: 0 failed.
- `sitl`, pinned ArduCopter 4.7.0: 132 parameters read back equal, 0
  differ. 2 are not in SITL: `BRD_ALT_CONFIG`, `BRD_SER1_RTSCTS`. SITL sent
  its whole table (1375 parameters). `RC_OPTIONS` reads 8738 and
  `FLTMODE_GCSBLOCK` reads 16. The slow tests give both lines to SITL
  through `SitlInstance`, which writes 6 significant digits (B-F69); both
  values are shorter, so they reach SITL as written.

What these checks do not prove: that a value is right for this vehicle.
SITL accepts a value that is out of range, and the metadata file lists some
names that a given firmware build does not have. The real FC is the last
check (section 6, step 8).

### SITL flight with the baseline (simulated, Provisional)

One flight for each column, on 2026-11-27: pinned SITL 4.7.0, the cone
frame `cone_x.json`, calm air, speedup 2, commands from the ground station
link only. The right column adds the 71 flight parameters of the baseline
as defaults. The radio, serial, battery sensor, compass, GPS, DShot and
logging names were left out, because they change how SITL itself runs. This
is not evidence for the real vehicle. The script that flew it is a scratch
file and is not in the repo, so these numbers are a one-time observation.

| Quantity | SITL defaults, cone frame | With the baseline |
| --- | --- | --- |
| Hover at 10 m, 20 s: altitude standard deviation | 0.001 m | 0.004 m |
| Hover throttle (`VFR_HUD`) | 20.0 % | 23.9 % |
| Roll, pitch standard deviation in hover | 0.02, 0.04 deg | 0.02, 0.04 deg |
| Peak speed for a 2 m/s north setpoint | 1.99 m/s | 1.99 m/s |
| Peak speed for an 8 m/s setpoint | 8.08 m/s | 8.12 m/s |
| Speed 8 s after the setpoints stop (`GUID_TIMEOUT` 3) | 0.07 m/s | 0.06 m/s |
| Peak climb, peak sink for 2 m/s setpoints | 2.04, 1.93 m/s | 2.13, 2.13 m/s |
| 5 m/s run to the north | No fence: the script stopped it at 120 m, in GUIDED | "Circle fence breached" at 80.0 m; the FC went to RTL, came back at 5.0 m/s, landed and disarmed |

What it shows:

- The start tune, the lower `PSC_D_ACC` gains and the first-flight limits
  fly in SITL. The hover throttle reads higher because `MOT_THST_EXPO` 0.49
  does not agree with the frame file's 0.65.
- The fence at 80 m changes the mode to RTL. The mission then sees a mode
  that is not GUIDED (T20).
- `WP_SPD`, `WP_SPD_UP` and `WP_SPD_DN` do not limit velocity setpoints.
- Before a position estimate, SITL reported "PreArm: Fence enabled, need
  position estimate".

Two earlier tries of the baseline flight got no telemetry after one stream
request, when the flight was the second SITL instance of one process. A
repeated request fixed it. The cause was not isolated. It is a property of
the scratch script, not a known property of the baseline.

## 11. Companion-loss failsafe (contract B-D5)

Decision B-D5 (2026-11-28): when the companion stops in autonomous flight,
the FC goes to RTL by itself. Decision B-D6 gives the rule behind it: the FC
owns the failsafes, and no safety function depends on the Cubie. The five
lines are in section 3.6. All of this section is from the ArduCopter 4.7.0
source and from the pinned SITL. Nothing here is Measured on the vehicle.

### 11.1 What the FC does

The companion sends one MAVLink `HEARTBEAT` each second to the FC (system 1,
component 191, type "onboard controller"; contract [F1] (c), B-F3). The FC
uses ArduCopter's ground-station failsafe to watch it.

Facts from the 4.7.0 source (`GCS_MAVLINK::handle_heartbeat`,
`GCS::sysid_is_gcs`, `Copter::failsafe_gcs_check`,
`Copter::failsafe_gcs_on_event`, `AP_Arming_Copter::gcs_failsafe_check`):

- The FC counts a `HEARTBEAT` by its source system ID only. The ID must be
  `MAV_GCS_SYSID`. The MAVLink type and the component ID are not used. An
  `RC_CHANNELS_OVERRIDE` or a `MANUAL_CONTROL` from that system ID counts
  too, also with `RC_OPTIONS` bit 1: the FC drops the channel values, not
  the sign of life (`GCS_MAVLINK::handle_rc_channels_override`; B-F90).
- The failsafe is not active until the FC gets a first heartbeat from that
  system ID after power-on.
- The failsafe starts when the time since the last heartbeat is more than
  `FS_GCS_TIMEOUT`. In SITL the FC acted 3.0 to 3.3 s after the last one.
- The action depends on the state. `FS_OPTIONS` bit 4 keeps a pilot mode
  out of it. Bit 3 keeps a landing (decision B-D12, 2026-11-29; before
  that the file held 16).

| State when the heartbeat stops | What the FC does | Message |
| --- | --- | --- |
| Disarmed | No action. It then refuses to arm until the heartbeat comes back | `GCS Failsafe`, then `PreArm: GCS failsafe on` |
| Armed on the ground | Disarms | `GCS Failsafe - Disarming` |
| GUIDED in flight | RTL. With no position: Land (source; not tested) | `GCS Failsafe` |
| ALT_HOLD in flight (the pilot flies) | No mode change. The pilot keeps control | `GCS Failsafe - Continuing Pilot Control` |
| LAND in flight | The landing continues (`FS_OPTIONS` bit 3, B-D12). With `FS_OPTIONS` 16 the FC went to RTL (point 3 of 11.5) | `GCS Failsafe - Continuing Landing` |
| RTL | Stays in RTL. In the landing part of RTL the FC changes to LAND, waits 4 s and lands (bit 3) | `GCS Failsafe`; in the landing part `GCS Failsafe - Continuing Landing` |

When the heartbeat comes back, the FC sends `GCS Failsafe Cleared`. It does
not change the mode back. The mission sees a mode that is not GUIDED and
goes to `ABORT` (T20).

The radio failsafe (`FS_THR_ENABLE`) is a separate check. Each failsafe acts
when it starts. Neither one stops the other. A radio loss gives RTL also in
ALT_HOLD, with or without the companion.

A ground station (Mission Planner, system 255) does not count. It cannot
start the failsafe and it cannot hold it off.

### 11.2 SITL results (simulated, Provisional)

Pinned SITL 4.7.0, `copter.parm`, the default quad, speedup 1, 2026-11-28.
The defaults file had the five companion-loss lines and these baseline
lines: `FS_THR_ENABLE`, `FS_THR_VALUE`, `RC_FS_TIMEOUT`, `FLTMODE_CH`,
`FLTMODE1` to `FLTMODE6`, `RC5_OPTION`, `RC6_OPTION`, `RC8_OPTION`,
`ARMING_RUDDER`, `GUID_TIMEOUT`, `GUID_OPTIONS`, `ARMING_SKIPCHK`, the six
RTL and LAND lines, `PILOT_SPD_UP` and `PILOT_SPD_DN`. The full baseline was
not loaded: the battery, fence, sensor and tuning lines change how SITL
itself runs (section 10). The radio was SITL's RC input port (sticks, and
the mode switch on channel 6). The "stand-in" is a MAVLink client on SERIAL1
that sends the same heartbeat as fc_link, from system 1, component 191. The
scratch script is not in the repo; `test_f_companion_loss.py` keeps the
GUIDED case as a SITL test, with fc_link's own heartbeat. That test passes
on the pinned SITL: 3 runs in a row, about 62 s each (contract B-F47). Times
are from the last heartbeat that was sent.

| Case | Runs | Result |
| --- | --- | --- |
| GUIDED hover at 10 m, the stand-in stops (heartbeat and 10 Hz setpoints) | 5 | RTL after 3.0 to 3.1 s, armed, `GCS Failsafe`. One run continued to the end: landed and disarmed in RTL |
| The same with the real `companiond --real-fc` on SERIAL1, killed with SIGKILL | 4 | RTL 3.2 to 3.3 s after its last heartbeat (3.2, 3.3, 3.3 and 3.2 s). Its heartbeat period was 0.98 to 1.03 s |
| The same (stand-in) with a ground station heartbeat (system 255) at 1 Hz on SERIAL0 | 2 | The same: RTL after 3.0 and 3.3 s. The ground station does not hold the failsafe off |
| Control: `MAV_GCS_SYSID` not set (255), ground station connected, the stand-in stops | 2 | No failsafe, GUIDED for 12 s. RTL only after the ground station also stopped (second run: 3.1 s after its last heartbeat). So the line `MAV_GCS_SYSID` 1 is necessary |
| The heartbeat comes back 12 s after the failsafe (stand-in 2 runs, a second `companiond` start 2 runs) | 4 | `GCS Failsafe Cleared`. The FC stayed in RTL. In the second `companiond` run the message came 0.2 s after the first heartbeat of the new process |
| The real `companiond` killed and started again at once | 2 | Its next heartbeat came 2.0 s (first run) and 1.0 s (second run) after the last one. No failsafe. The vehicle stayed in GUIDED (point 1 of 11.5). The gap is not a constant: see below the table |
| ALT_HOLD hover at 5 m flown with the sticks, the stand-in stops, `FS_OPTIONS` 16 | 4 | `GCS Failsafe - Continuing Pilot Control` after 3.0 to 3.3 s. No mode change |
| The same with `FS_OPTIONS` 0 | 2 | RTL after 3.0 and 3.3 s. The FC takes the vehicle from the pilot. This is why the file holds 16 |
| After that ALT_HOLD case: the pilot selects GUIDED, the companion is still stopped | 2 | GUIDED accepted. The vehicle held its position for 12 s. No RTL (point 2 of 11.5). After the heartbeat came back and stopped again: RTL after 3.2 and 3.3 s |
| After that ALT_HOLD case: radio failsafe (throttle below `FS_THR_VALUE`) | 2 | `Radio Failsafe`, RTL |
| GUIDED hover: radio failsafe first, then the stand-in stops, then the radio comes back | 2 | RTL at the radio failsafe. `GCS Failsafe` 3.1 and 3.3 s after the last heartbeat, still RTL. `Radio Failsafe Cleared`, still RTL |
| GUIDED hover: the stand-in stops, then radio failsafe | 2 | RTL after 3.1 s in both runs. Then `Radio Failsafe`, still RTL |
| LAND at 9 m (asked by the ground station), the stand-in stops | 2 | RTL after 3.1 s in both runs. These runs had `FS_OPTIONS` 16. With 24 the landing continues (section 12.5, row 11) |
| On the ground, disarmed: the stand-in stops | 2 | `GCS Failsafe` after 3.1 and 3.3 s, no mode change. Arming refused for the yaw stick and for a MAVLink command (`PreArm: GCS failsafe on`). After the heartbeat came back: `GCS Failsafe Cleared`, and the yaw stick armed |
| Armed on the ground in ALT_HOLD: the stand-in stops | 2 | `GCS Failsafe - Disarming` after 3.2 s |
| No heartbeat from system 1 since power-on (nothing on SERIAL1) | 2 | No failsafe and no pre-arm message. The pilot armed with the yaw stick in ALT_HOLD, climbed, hovered, landed and disarmed. In GUIDED the yaw stick did not arm (`Arm: Guided mode not armable`), but a MAVLink arm and takeoff from the ground station (system 255) did; the vehicle then hovered in GUIDED with no failsafe |
| An `RC_CHANNELS_OVERRIDE` of channel 6 from system 255 | 2 | Ignored: channel 6 and the mode did not change. There was no control run with the default `MAV_GCS_SYSID` |

The plan was 2 runs for each case, and 4 for the `companiond` kill. The
first session ended early, so six cases were short of that: the control,
the fast restart, the second `companiond` start, "stand-in stops, then
radio failsafe", LAND, and the `companiond` kill. Their missing runs were
done later on 2026-11-28 (contract B-F49). The first runs were in the Docker
container on a Mac. The later runs were on a Linux x86-64 machine. A new
scratch script flew them, because the first script is not in the repo. The
new one is not in the repo either. In the later runs the pilot's switch (channel 6)
selected GUIDED, the ground station armed and took off, and each
`companiond` kill came less than 20 ms after a heartbeat.

In each of the six cases the FC did the same as in the first run. One
number is different: the gap of the fast restart, 1.0 s and not 2.0 s. In
the second run the new process sent its first heartbeat 0.97 s after its
start. So the gap of a restart with no delay is the age of the last
heartbeat at the kill (0 to 1 s) plus the start time of the process (about
1 s on that machine). The first run did not record the age of the last
heartbeat at its kill. The start time on the Cubie is not known.

Not run at all: the failsafe with no position estimate, and a gate or
harness run with these lines.

### 11.3 Bench check (propellers off)

Do this after step 8 of section 7. Mission Planner is on USB, and its
Messages tab is open.

1. Read the five parameters back: `FS_GCS_ENABLE` 1, `FS_GCS_TIMEOUT` 3,
   `MAV_GCS_SYSID` 1, `MAV_GCS_SYSID_HI` 0, `FS_OPTIONS` 24.
2. Start the companion in its bench mode. No failsafe message must show.
3. Stop the companion (`systemctl stop skyweave-companion`). After about
   3 s Mission Planner must show `GCS Failsafe`. Mission Planner stays
   connected during this step. If the message does not show, Mission
   Planner or a different device sends heartbeats as system 1: find it.
4. Look at the pre-arm messages: `PreArm: GCS failsafe on` must be there.
5. Start the companion again. Mission Planner must show
   `GCS Failsafe Cleared`.
6. Pull the companion's UART plug while it runs. The result must be the
   same as in step 3. Connect it again.
7. Stop the companion with `kill -9` and let systemd start it again:
   `sudo kill -9 "$(systemctl show -p MainPID --value skyweave-companion)"`.
   Pass: Mission Planner shows `GCS Failsafe` 2 to 3.5 s after the kill, and
   `GCS Failsafe Cleared` only later, when the new process is up. Then read
   the delay from the log:

   ```bash
   sudo journalctl -u skyweave-companion -o short-precise --since=-2min \
     | grep -E 'Main process exited|Scheduled restart job|skyweave-run: start:'
   ```

   systemd writes `Main process exited, code=killed, status=9/KILL` when the
   process ends, and `Scheduled restart job` when the delay is over. The
   launcher writes `skyweave-run: start:` when it starts the new process.
   Pass: the `skyweave-run: start:` line is 5.0 s or more after the
   `Main process exited` line (contract B-D9, section 11.6). With
   `RestartSec=1` this time is near 1 s, so the check can fail. Do not use
   the log lines of the companion itself for this time. The companion
   writes lines at its start and for warnings only, so the time between its
   lines also holds the time that the old process ran.
   Do it three times. The second and third delays are longer (6.6 and
   8.7 s). Then do it one time with `sudo kill` (SIGTERM). The process then
   ends with exit code 0, and systemd writes no `Main process exited` line.
   The pass line for that case is the FC messages only: `GCS Failsafe`,
   then `GCS Failsafe Cleared`. A `systemctl restart` is a different case:
   it does not wait, and the FC can show nothing.
8. Power the FC off and on with the Cubie off. No failsafe message and no
   `GCS failsafe on` pre-arm message must show.

SITL cannot show these, so the bench is the first evidence: the real UART
at 921600 baud, the heartbeat timing of the Cubie under CPU load (percepd),
the system ID that the owner's Mission Planner uses, and the time the
Cubie needs to start.

### 11.4 A bench session or a manual flight with no Cubie

- If the Cubie is off or disconnected from power-on of the FC, do nothing.
  The failsafe is not active before the first heartbeat, and the FC arms.
- If the companion ran and then stopped, the FC refuses to arm
  (`PreArm: GCS failsafe on`). Start the companion again, or power the FC
  off and on with the Cubie off.
- To switch the failsafe off: set `FS_GCS_ENABLE` 0 in Mission Planner,
  then power the FC off and on. From the source: with 0 the FC stops the
  check, so a failsafe that is already active does not clear without the
  restart. This was not tested, because parameters reach SITL only through
  its defaults file. Set `FS_GCS_ENABLE` back to 1 before an autonomous
  flight. "Compare Params" (section 6) shows the difference.
- A manual flight in ALT_HOLD with the Cubie on board needs no change. If
  the companion stops, the pilot keeps control.

### 11.5 Open points for the owner

1. **A companion that starts again in less than 3 s.** The FC then sees no
   loss. The new companion process is not primed and sends no setpoint
   (E1-F6), so the vehicle stops and holds its position in GUIDED. The
   pilot's switch is the exit. The service file had `RestartSec=1`. In the
   SITL container the gap was 2.0 s, and 1.0 s in a second run (B-F49).
   Closed on 2026-11-28 by contract B-D9:
   the service file now has `RestartSec=5` (section 11.6). The gap on the
   Cubie is still not measured. Still open: a restart by the operator
   (`systemctl restart`, `install.sh`) does not wait.
2. **A companion that stopped before the pilot selected GUIDED.** The
   failsafe acts one time, when it starts. In ALT_HOLD it does nothing.
   When the pilot then selects GUIDED, the vehicle holds its position and
   the FC does not go to RTL. The mission cannot launch with no companion,
   so this needs a switch move into GUIDED with a dead companion.
3. **LAND.** With `FS_OPTIONS` 16, a vehicle in LAND went to RTL when the
   companion stopped. Decision B-D12 needs a landing that continues, so
   the file now holds 24: bit 3 ("continue if landing") is set. It also
   keeps a landing through a radio failsafe and a battery failsafe.
   Section 12.5 (rows 11 to 14) has the SITL results, and point 3 of 12.9
   lists the side effects for the owner.
4. **Before the first heartbeat there is no protection.** A vehicle that
   never heard the companion flies as before B-D5. A ground station can
   arm and take off in GUIDED with no companion.
5. **System ID 1 belongs to the vehicle.** Do not set a ground station to
   system ID 1. Do not add a second MAVLink device that sends heartbeats as
   system 1 (an OSD or a telemetry bridge): it would hold the failsafe off.
6. **A false start.** If the companion sends nothing for more than 3 s
   (a stall, a UART fault), the FC goes to RTL and the mission goes to
   `ABORT`. One lost heartbeat (a 2 s gap) does not start it.
7. **The SITL harness does not exercise this failsafe.** In SITL mode
   fc_link sends no heartbeat (only the `real_fc` mode does), so the FC
   never gets a first one. Also, the FC ignores the harness's RC override
   of the mode switch: with `MAV_GCS_SYSID` 1 it drops an override from
   system 255, and with `RC_OPTIONS` 8738 (B-D14) it uses no override from
   any system. A gate run with the baseline as a defaults file (section 5)
   needs both points solved first. The harness pilot must then play the
   radio on SITL's RC input port.

### 11.6 Restart delay of the companion (contract B-D9)

Decision B-D9 (2026-11-28): the Cubie service starts the companion again
only after a delay longer than `FS_GCS_TIMEOUT`. The FC then sees the loss
of a crashed companion and goes to RTL before the new process sends its
first heartbeat. `v2/deploy/cubie/skyweave-companion.service` has
`RestartSec=5`. The rule is `RestartSec` more than `FS_GCS_TIMEOUT` plus
1.5 s. The fast test `v2/tests/drone/test_f_companion_restart.py` reads this
parameter file and the service file and fails when the rule is broken.
`check_params.py` does not hold this rule: its rules take the parameter
values only.

**If you change `FS_GCS_TIMEOUT`, change `RestartSec` too.** The Cubie
README (section 6.1) has the service side and the paths that do not wait.

SITL results (simulated, Provisional; contract finding B-F52). The setup is
that of 11.2, at 10 m, with a ground station heartbeat on SERIAL0. The real
`companiond --real-fc` ran on SERIAL1, started by the Cubie launcher
`skyweave-run`. That machine has no systemd: a loop in a scratch script took
its place (after the exit, wait the delay, start the launcher again). The
signal came right after a heartbeat, which gives the shortest gap, except
where the table says a different time. "Gap" is the time between the last
heartbeat of the old process and the first of the new one, at SITL's port.

| Case | Runs | Gap | What the FC did |
| --- | --- | --- | --- |
| Delay 5 s, SIGKILL | 3 | 6.12 to 6.14 s | `GCS Failsafe` and RTL 3.09 to 3.29 s after the last heartbeat, 2.83 to 3.05 s before the new one |
| Delay 5 s, SIGTERM (exit code 0 after 0.1 s) | 3 | 6.17 to 6.38 s | RTL after 3.01 to 3.15 s, 3.04 to 3.23 s before the new heartbeat |
| Delay 5 s, SIGKILL 0.50 s and 0.95 s after a heartbeat | 2 | 6.89 and 7.12 s | RTL after 3.33 and 3.02 s |
| Delay cut to 3.9 s, SIGKILL. With the start time of 1.1 s this gives the smallest gap that the service file permits | 3 | 4.96 to 5.09 s | RTL after 3.01 to 3.16 s, 1.80 to 2.08 s before the new heartbeat |
| Control: the old delay of 1 s, SIGKILL | 2 | 2.19 and 2.26 s | No failsafe. GUIDED (point 1 of 11.5) |
| Control: SIGTERM and a new start at once, as `systemctl restart` does | 2 | 1.25 and 1.37 s | No failsafe. GUIDED |

In the 11 runs with a failsafe, `GCS Failsafe Cleared` came 0.04 to 0.28 s
after the new heartbeat, and the FC stayed in RTL, armed. The launcher
needed 1.05 to 1.36 s from its start to the first heartbeat on that machine.

The FC acted 3.01 to 3.33 s after the last heartbeat. ArduCopter 4.7.0 does
its ground-station failsafe check in its 3 Hz loop (source reading by the
reviewer of this work, contract finding B-F54), so about 0.33 s after the
timeout is the latest.

The restart lines of the service file ran under a real systemd 255.4 on a
development machine (contract finding B-F54): the delays were 5 s or more,
and no timer fired early. Not known without the board: the systemd version
of the board and this unit under it, the start time of the companion on the
Cubie (it only adds to the gap), and the time the board needs to start
again after a power loss (contract finding B-F53). Step 7 of 11.3 is the
bench check.

## 12. Emergency stop in two stages (contracts B-D12 and B-D10)

Decision B-D12 (Samuel, 2026-11-29): "Estop should be just landing ideally
with maybe estop again to fall, we need to make sure it's failproof." So the
emergency stop has two stages. Stage 1 makes the vehicle land where it is.
Stage 2 stops the motors, and the vehicle falls. Stage 2 is the last resort.
It is the motor stop of decision B-D10.

The same day he chose the pilot's control: "One button pressed twice", on a
RadioMaster Pocket, and only that transmitter for now. The transmitter
makes the two presses into two RC channels. That part is decision B-D13
(`v2/deploy/radio/`). This section is the FC side. It says what the FC does
with the two channels, and what it needs from any transmitter (12.2).

Design rule B-D6 stands: the radio and the FC own both stages. Neither
stage needs the Cubie or Wi-Fi.

| Stage | RC channel | Baseline lines (section 3.3, 3.6) |
| --- | --- | --- |
| 1: land | 7 high | `RC7_OPTION` 18 (LAND Mode). `FS_OPTIONS` 24: bit 3 keeps a landing through a failsafe. `PILOT_THR_BHV` 0: a throttle stick does not cancel a landing |
| 2: motor stop | 5 low (the arm switch channel) | `RC5_OPTION` 165 (Arm / Emergency Motor Stop). `DISARM_DELAY` 10. No channel has option 31 |

Two more lines keep the Cubie's side out of the stages. `RC_OPTIONS` 8738
(bit 1, decision B-D14): the FC uses no RC override, so no MAVLink system
can hold channel 7 or channel 5 against the radio. `FLTMODE_GCSBLOCK` 16
(decision B-D15): a MAVLink mode command cannot select GUIDED, so it cannot
give a landing back to the Cubie's setpoints.

The two stages are Chosen (B-D12). Each channel and each value is
Provisional. All of this section is from the pinned SITL (ArduCopter 4.7.0)
and from the 4.7.0 source. Nothing here is Measured on the vehicle.

### 12.1 What the FC does

The FC reads a switch channel as "low" below 1200 us, as "high" above
1800 us, and as "middle" between them. It acts on a new position when the
position has held for 0.2 s (4.7.0 source, `RC_Channel::read_3pos_switch`
and `debounce_completed`).

**Stage 1, channel 7 (`RC7_OPTION` 18).** The FC acts on a change of the
channel, not on its level. High selects LAND one time. After that, LAND is a
mode like each other mode: the next mode change from a different source
ends it.

| Channel 7 and state | What the FC does | Message |
| --- | --- | --- |
| Low to high in flight: GUIDED, RTL, ALT_HOLD, a takeoff climb | LAND 0.2 to 0.3 s after the FC reads the channel. The vehicle stops, holds its horizontal position and goes down at 0.5 m/s (`LAND_SPD_MS`). Velocity setpoints from the Cubie have no effect in LAND | None |
| Low to high when the FC is in LAND already | Nothing changes. The descent goes on at the same rate | None |
| Low to high, armed on the ground before the lift-off | LAND. The FC disarms 1.2 s later. The vehicle does not leave the ground | `Disarming motors` |
| High, the vehicle touches the ground | The FC disarms 2.4 to 2.5 s after the touchdown. The mode stays LAND | `Disarming motors` |
| High, disarmed, mode LAND | No arm from the arm switch and no MAVLink arm. A forced MAVLink arm passes, and the FC disarms again 2 s later | `Arm: Land mode not armable` |
| High, and a radio, companion-loss or battery failsafe starts in the landing | The landing continues (`FS_OPTIONS` bit 3). If the landing is less than 4 s old, the descent waits until it is 4 s old | `Radio Failsafe - Continuing Landing`, `GCS Failsafe - Continuing Landing`, `Battery Failsafe - Continuing Landing` |
| High to low or to middle, and the FC is in LAND | The FC goes back to the mode of the mode switch, 0.5 s after it reads the channel. With the mode switch at GUIDED that is GUIDED, in flight too | None |
| High to low, and the FC is in a different mode | Nothing | None |
| High, and the mode switch moves | The FC goes to the mode of the new switch position. The landing ends | None |
| High, and a MAVLink mode command to GUIDED comes (from the Cubie or a ground station) | Refused (`FLTMODE_GCSBLOCK` 16, B-D15). The landing continues | `Mode change to Guided failed: GCS entry disabled (FLTMODE_GCSBLOCK)` |
| High, and a MAVLink mode command to RTL or to a mode other than GUIDED comes | The FC obeys it. The landing ends (12.5, rows 27 and 28) | None |
| High, and an `RC_CHANNELS_OVERRIDE` comes that holds channel 7 low | No effect (`RC_OPTIONS` bit 1, B-D14). The FC reads the radio | None |
| High when the FC gets power | LAND 3 s after the start. No arm in LAND. When the mode switch then moves, the FC leaves LAND, and it can be armed and flown with channel 7 still high | `Arm: Land mode not armable` |
| A radio failsafe is active | The FC does not read the channel. When the link is back, a position that differs from the one before the loss acts | `Radio Failsafe` |

**Stage 2, channel 5 (`RC5_OPTION` 165).** The FC acts on the level here:
the stop is active as long as the channel is low. "Low" is the arm switch
at "disarmed". "High" is the arm switch at "armed".

| Channel 5 and state | What the FC does | Message |
| --- | --- | --- |
| Low, disarmed | It refuses each arm: a MAVLink arm (from the Cubie or a ground station) and the yaw stick | `Arm: Motors Emergency Stopped` |
| Low to high in ALT_HOLD, disarmed | It arms 0.2 s later. The motors turn at idle 2 s after that | `Arming motors` |
| Low to high in GUIDED, RTL or LAND, disarmed | It does not arm. The stop is released: in GUIDED a MAVLink arm then passes | `Arm: Guided mode not armable`, `Arm: RTL mode not armable`, `Arm: Land mode not armable` |
| Middle (1200 to 1800 us), disarmed | The stop is released and the FC does not arm. A MAVLink arm passes | None |
| High when the FC gets power | It does not arm, and the stop is active. No arm passes until the channel goes low one time | `PreArm: Motors Emergency Stopped` |
| High to low, armed, in any mode (LAND too), on the ground or in flight | The motor outputs go to the stop value 0.2 to 0.3 s after the FC reads the channel. The FC stays armed. The mode does not change | None |
| The channel stays low | The FC disarms 5.0 s after the stop (half of `DISARM_DELAY`). On the ground the time since arming counts: after more than 5 s armed on the ground, it disarms at once | `Disarming motors` |
| Back to high before the FC has disarmed | The motor outputs come back 0.24 s later, in flight too | None |
| Back to high after the FC has disarmed in flight | The channel does not arm, in GUIDED and in ALT_HOLD with the throttle stick at centre. The vehicle falls to the ground (section 12.6) | `Arm: Guided mode not armable`, `Arm: Throttle (RC3) is not neutral` |
| High, armed on the ground, throttle low | The FC disarms 10 s after arming (`DISARM_DELAY`), in ALT_HOLD and in GUIDED | `Disarming motors` |
| High, in flight | No automatic disarm (30 s hover in GUIDED and in ALT_HOLD) | None |
| A radio failsafe is active | The FC does not read the channel. When the radio link comes back, the position at that moment acts | `Radio Failsafe` |

A forced MAVLink arm (the Mission Planner "force arm") passes with channel 5
low. The motor outputs stay at the stop value, and the FC disarms by itself
after 5 s. The Cubie never sends a forced arm.

The yaw stick (`ARMING_RUDDER` 2) still arms and disarms while channel 5 is
high.

### 12.2 What the FC needs from the transmitter

This is the contract of the FC side with any transmitter. The Pocket setup
of B-D13 (`v2/deploy/radio/channel_contract.yaml`) is checked against it,
and a later transmitter must be too. Values are pulse widths as the FC shows
them (`RC_CHANNELS`). Times are FC time on the pinned SITL, from the moment
the FC reads the new value. The time of the radio link comes on top
(B-F77).

**Channel values.**

| Channel | State | Value the FC needs | What the FC reads |
| --- | --- | --- | --- |
| 5 | Armed, or may arm | Above 1800 us (nominal 2000) | "High": the stop is released; a change to high arms in a pilot mode |
| 5 | Stage 2, and "disarmed" | Below 1200 us (nominal 1000) | "Low": the motor stop is active |
| 5 | Never send | 1200 to 1800 us | "Middle": the stop is released and nothing arms (SITL on the ground, 2 runs; 4.7.0 source). In stage 2, before the FC has disarmed, a middle value would start the motors again as a high value does (source, not run) |
| 7 | Normal | Below 1200 us (nominal 1000) | No request |
| 7 | Stage 1 | Above 1800 us (nominal 2000) | LAND, at the change to high |
| 7 | Never send | 1200 to 1800 us | "Middle" ends a landing in the same way as low (SITL on the ground, 2 runs) |
| 6 | Mode switch | 1000, 1500 or 2000 us; the centre must be inside 1491 to 1620 us | ALT_HOLD / GUIDED / RTL (section 3.3) |

**Timing.**

| Item | What the FC needs | Why (evidence) |
| --- | --- | --- |
| Stage 1 | Channel 7 high for 0.2 s at least, with no gap. The FC is in LAND 0.2 to 0.3 s after its first read | The FC waits until a new position has held for 0.2 s (source). SITL: a high pulse of 100 ms and of 160 ms did nothing, and one of 300 ms gave LAND (row 39) |
| Stage 1 must stay | Channel 7 stays high until the vehicle is on the ground and disarmed. It must not go low or to the middle in flight for any reason but a deliberate action of the pilot. A transmitter restart must not put it low | When channel 7 leaves high, the FC goes back to the mode of the mode switch after 0.5 s. With the switch at GUIDED the vehicle stops its descent and hovers in GUIDED, in the Cubie's hands again (12.5, rows 20 to 23). Nothing in the FC parameters can hold LAND |
| Stage 2 | Channel 5 low for 0.2 s at least. The motor outputs stop 0.2 to 0.3 s after the FC's first read | SITL: a low pulse of 100 ms and of 160 ms did nothing, and one of 300 ms stopped the motors (row 39) |
| Stage 2 must stay | Channel 5 stays low for 5 s at least after the stop, and until the pilot arms again on purpose. It must not go high or to the middle sooner | The FC disarms 5.0 s after the stop (half of `DISARM_DELAY`). Before that, a high or middle value starts the motors again after 0.24 s, in flight too, and also when it comes as the first frame after a radio failsafe (rows 64, 65). The 5 s run in a radio failsafe too (row 66) |
| Stage 2 after stage 1 | Any time after stage 1, also in the same RC frame. No wait is needed for the FC | SITL, channel 5 low 0, 50, 200 and 500 ms after channel 7 high: LAND and the motor stop both came each time (row 36) |
| Stage 2 without stage 1 | Allowed. Channel 5 low alone stops the motors in each mode | SITL: GUIDED, RTL and LAND (rows 30 to 33), ALT_HOLD (B-F56) |
| Reset on the ground | First the mode switch out of GUIDED (pilot). Then channel 7 low while channel 5 is low. Channel 5 goes high only after that, not in the same frame. Not sooner than 5 s after a motor stop | SITL, the orders of row 46. With channel 5 high first or in the same frame, the FC tries to arm in LAND, refuses, and does not try again when channel 7 goes low: the arm switch must then go low and high one more time. No order arms the vehicle by surprise |
| Power-on of the transmitter | Channel 5 low and channel 7 low in the first frames, when the vehicle is on the ground | A channel 5 that comes up high where the FC last saw it low is an arm command. Since B-D16 the Pocket sends channel 7 high in that frame too: the FC armed in ALT_HOLD and went to LAND in the same heartbeat, 0.34 to 0.36 s after the first frame, and disarmed 2.0 s after the arm, before the motors turned (row 43). Before B-D16, with channel 7 low, it armed in ALT_HOLD and the motors turned at idle 2 s later. A channel 7 that comes up high alone puts the FC in LAND |
| Restart of the transmitter in flight | Channel 5 comes back as it was (high). Channel 7 comes back high, or as it was; never low where it was high | Channel 5 low in the first frame back stops the motors after 0.3 s. Channel 7 low after high ends the landing. Channel 7 high after low is a LAND request: LAND 0.24 to 0.26 s after the FC read it, also in RTL from the radio failsafe (row 25). High before and after the loss: LAND holds (rows 23 and 76). Since B-D16 the Pocket brings channel 7 back high whenever the arm switch is high |
| Link loss | The receiver sends nothing to the FC (no frames). It must not send channel 5 low, channel 7 high, or the last values with a "good" flag | The FC then makes its own radio failsafe: RTL, or the landing continues. With "channel 5 low on link loss" each link loss would be a fall |
| At the launch | Channel 7 low | The FC does not refuse a launch with channel 7 high: when the mode switch moves, it leaves LAND and can be armed (SITL). Then a press gives no stage 1 |
| Other controls | No stick, trim, mix or second switch moves channel 5 or channel 7 | Lint rules R08, R21 and R25 hold the FC side: one arm channel, one LAND channel, no FC function on a spare channel |

The rows "power-on" and "restart in flight" ask for opposite things on
channel 5, and a transmitter cannot know whether the vehicle is in flight.
The FC cannot help: it treats both cases the same. B-D13 chose "channel 5
follows the arm switch" for the Pocket, so that a restart in flight stops no
motor, and it leaves the ground case to the transmitter's switch warning
and to the pilot (row 43 of 12.5). Decision B-D16 adds channel 7 high at
each start with the arm switch high. In flight that makes each restart a
landing (row 25). On the ground the FC still arms, takes LAND, and disarms
at the end of its 2 s arming delay (row 43).

The Pocket setup of B-D13 with B-D16 does not give what the tables ask in
two cases (`v2/deploy/radio/README.md`, sections 3.5 and 3.5.1):

- Power-on with a saved stage 1 latch, or with the arm switch high (B-D16).
  Channel 7 is high in the first frames, on purpose. The FC goes to LAND
  and stays disarmed until the transmitter's reset (rows 43, 45 and 70).
- A restart less than 5 s after stage 2 from the button. Channel 5 comes
  back high, and since B-D16 channel 7 comes back high too. If the link is
  back while the FC has not taken the fallen vehicle for landed, the motors
  start again in LAND (rows 72 and 74). Later than that the FC disarms at
  the return or before it (rows 71 and 73). Contract findings B-F84 and
  B-F97. The pilot's rule closes it: after stage 2 from the button, also
  set the arm switch to disarmed (row 75).

A restart less than 5 s after press 1 is no longer such a case. Before
B-D16 channel 7 came back low and the landing ended (row 23). Since B-D16
it comes back high, and LAND held (rows 23 and 76).

**What the transmitter cannot leave to the FC.**

- The FC acts on a change of channel 7, one time. It does not hold LAND
  against the mode switch, a MAVLink mode command to RTL or to a mode other
  than GUIDED, the fence or a channel 7 that goes low. A GUIDED command
  over MAVLink is refused (B-D15). So "stage 1 is active" on the transmitter does not prove
  that the vehicle is landing.
- To ask for LAND a second time, channel 7 must go low for 0.2 s at least
  and then high again. A low pulse of 0.3 s did that in SITL: LAND came
  back 0.6 s after the start of the pulse. In a landing that still ran,
  the same pulse cost 0.1 s in GUIDED and no height (2 runs each).
- During a radio failsafe the FC reads no switch. Neither stage acts until
  the link is back.

### 12.3 The pilot's procedure

The controls, as the FC sees them. The names of the Pocket's switches are in
`v2/deploy/radio/README.md` (B-D13). Decision B-D18 says that they stand for
now; each assignment stays Provisional.

| Stage | Do | Result | Channel |
| --- | --- | --- | --- |
| In flight | Tap the stop button and let go | Stage 1: the vehicle lands | 7 goes high and stays high |
| Stage 1 | Move no other switch | The vehicle keeps landing | None |
| Stage 1 | Let go, then press and hold the stop button, 2 s or more after the tap | Stage 2: the motors stop | 5 goes low and stays low |
| Any stage | Arm switch to disarmed | The motors stop at once | 5 goes low |
| Stage 2 from the button | Also set the arm switch to disarmed | The motors stay stopped after a transmitter restart | 5 stays low |
| Transmitter restart in flight | Move no switch. Press RTN on each screen. The button starts again: tap = land, then let go, press and hold = motor stop | Stage 1: the vehicle lands (B-D16). The first press never stops the motors | 7 high in the first frame |
| On the ground, after a stop | Mode switch to ALT_HOLD, arm switch to disarmed, throttle low, hands off the button. Wait for the tone (6 s), then 5 s more | The stop is cleared (the reset) | 7 low, 5 follows the arm switch |
| Normal flight | Mode switch | ALT_HOLD / GUIDED / RTL. RTL is the normal abort ([M11]) | 6 |

**Before power.** Transmitter on. Arm switch at "disarmed". Mode switch at
ALT_HOLD. Throttle low. The transmitter must show no active stage. Then
connect the battery. If the FC gets power while channel 5 is high, it shows
`PreArm: Motors Emergency Stopped`: set the arm switch to "disarmed", then
continue. If the FC gets power while channel 7 is high, it starts in LAND:
reset the transmitter's stop state first (B-D13).

**Manual flight (ALT_HOLD).**

1. Arm switch high. The FC arms. The motors turn at idle after 2 s.
2. Fly. If the vehicle stays on the ground with low throttle for 10 s, the
   FC disarms: set the switch low, then high.
3. After the landing: arm switch low.

**Autonomous flight (GUIDED).** The mission arms the vehicle by itself when
the pilot moves the mode switch into GUIDED (T03, [M12]). The FC accepts
that arm only when the stop of channel 5 is released. The transmitter cannot
arm in GUIDED. The order below is the one that flew in the SITL closed loop
(section 12.6). It needs a GPS position: without one the FC refuses RTL and
GUIDED, the mode stays ALT_HOLD, and the arm switch arms the vehicle.

1. Mode switch to RTL (high). Make sure that the FC shows RTL.
2. Arm switch high. The FC shows `Arm: RTL mode not armable`. That is
   correct: the FC is not armed, and the stop is released.
3. Mode switch to ALT_HOLD (low). The FC stays disarmed.
4. Prime the trial on the page.
5. Mode switch to GUIDED (centre). The mission arms and takes off.

Decision B-D11 (in `main` since PR #16) adds a second order. The mission
asks for the arm again while it waits in `LAUNCH`: one request each second,
for 15 s after the mode switch move (`launch_arm_window_ms`, [M12]). So the
arm switch can be the last step: prime, mode switch to GUIDED, then arm
switch high inside 15 s. That order flew in 2 scratch runs on SITL with the
lines of B-D10 (contract finding B-F64). It did not fly with `RC7_OPTION`
18 and `FS_OPTIONS` 24 in the file. The five steps above stay correct.

| Order | What happens |
| --- | --- |
| Prime, mode switch into GUIDED, arm switch high inside 15 s | The FC refuses each request while the switch is low. After the switch is high the mission arms and takes off by itself. B-F64, 2 runs: switch high 2.9 s after the mode switch; the request 0.1 s later was still refused; the request 1 s after that was accepted |
| Arm switch low, mode switch into GUIDED, and the switch stays low for 15 s | 16 requests, all refused. The mission logs `launch_arm:expired`, stops asking, and stays in `LAUNCH` (B-F64, 1 run). Switch high after that does not arm the FC. Mode switch out of GUIDED, then prime again |

Do not use these two orders:

| Order | What happens |
| --- | --- |
| Arm switch high in ALT_HOLD, then prime | The FC is armed, so the page refuses the prime (`rejected_state`, T01) |
| Prime, then arm switch high in ALT_HOLD, then the mode switch into GUIDED | The FC is armed on the ground. The mission waits (T03 needs a disarmed vehicle). After 10 s the FC disarms. Then the mission arms and takes off by itself, with no new action from the pilot |

Keep the throttle stick at centre in an autonomous flight. If the FC goes
to ALT_HOLD for any reason, the centre is a hover.

**Emergency.**

1. Tap the stop button and let go (stage 1). The FC goes to LAND 0.2 to
   0.3 s after it reads the channel. The vehicle stops and goes down at
   0.5 m/s. From the search altitude of 10 m it is on the ground after
   20 s, and the FC disarms 2.4 s later (SITL). The roll and pitch sticks
   still move the vehicle sideways: 0.76 m/s with the roll stick at
   1800 us (SITL). The
   throttle stick does nothing.
2. Only if the vehicle must come down now: stage 2. Let go, then press and
   hold the stop button, 2 s or more after the tap (B-D13, B-F87: the
   button up for half a second first, then held with no break until the
   siren, about 0.5 s). Or set the arm switch to disarmed: the motors stop
   at once, with no wait. The motors stop 0.2 to 0.3 s after the FC reads
   the channel, in each mode.
3. After stage 2 from the button, also set the arm switch to disarmed. The
   motors then stay stopped after a transmitter restart (rows 72 and 75).

**What stage 2 costs.** The vehicle falls. In SITL it hit the ground 1.9 s
after the stop from 10 m, at 11.8 m/s, and 1.4 s after the stop from 6 m, at
9.7 m/s. The FC disarms 5 s after the stop. Until then, channel 5 high again
starts the motors again: a stop of 1 s at 40 m cost 21 m. After the disarm
nothing starts them again in the air. Use stage 2 only when a fall is the
smaller harm.

**During stage 1.**

- Move no other switch. A move of the mode switch makes the FC leave LAND
  for the mode of the new position, channel 7 stays high, and LAND does not
  come back (12.5).
- Do not press the button again, unless the vehicle must fall.
- Watch the vehicle. It must go down. A fence breach or a mode command over
  MAVLink (RTL, or a mode other than GUIDED; B-D15 blocks GUIDED) can end
  the landing (12.5). A transmitter restart with the arm switch high does
  not: since B-D16 the transmitter comes back in stage 1, and LAND held
  through the gap and after it (rows 23 and 76). If the vehicle stops its
  descent or flies away: land it by hand (mode switch to ALT_HOLD), or let
  it come home (mode switch to RTL), or use stage 2.
- The next press after a release is stage 2 (let go, then press and hold,
  2 s or more after the tap), as long as the transmitter holds stage 1. After a transmitter restart
  the button starts again: the first press is the tap, also when it is
  held, and it never stops the motors. Then let go, press and hold for
  stage 2.

**After a stage 1 landing.** The FC is disarmed and in LAND. It does not arm
in LAND.

1. Mode switch to ALT_HOLD. Do this first.
2. Arm switch to disarmed. Throttle low. Hands off the button.
3. Wait for the tone (6 s), then 5 s more: the stop is cleared (the reset,
   B-D13). Channel 7 goes low, and the FC goes to the mode of the mode
   switch.

Step 1 matters. With the mode switch still at GUIDED the FC goes back to
GUIDED when channel 7 goes low. With the arm switch high a MAVLink arm then
passes (SITL). And when the trial was primed again on the page, the mission
takes this change from LAND to GUIDED for the pilot's launch move (T03; read
from the mission code, not run).

**Lost radio link.** The FC flies RTL by itself. A stage 1 landing that is
running continues (`FS_OPTIONS` bit 3). Neither stage acts during the link
loss. When the link is back, the FC acts on the channel values of that
moment: channel 5 low stops the motors, a channel 7 that is high where it
was low starts a landing, and a channel 7 that is low where it was high ends
a landing (12.5). So do not move the arm switch during a link loss, unless
the vehicle must fall when the link comes back. If the link loss was a
transmitter restart with the arm switch high, the transmitter comes back
in stage 1 (B-D16): the vehicle lands where it is, also when no stage was
active before. In SITL the FC went from RTL to LAND 0.24 to 0.26 s after it
read channel 7 (row 25). Move no switch, and press RTN on each screen (the
rule table).

The mode switch stays the normal abort (RTL, [M11]). Stage 1 is for "land
here, now". Stage 2 is the last resort.

### 12.4 Check of both stages before each flight

Do this on the ground, with the propellers on and nobody near the vehicle.
A ground station or the transmitter's telemetry shows the FC mode.

1. Arm switch at "disarmed" before the battery is connected. The
   transmitter shows no active stage.
2. Mode switch at ALT_HOLD. Press the stop button one time. The FC must
   show LAND. If it does not, do not fly.
3. Reset the stop state (B-D13: 6 s with the arm switch at "disarmed" and
   the throttle low). The FC must show ALT_HOLD again.
4. Arm switch high: the motors turn at idle.
5. Arm switch low: the motors stop at once. Wait for the disarm (5 s or
   less). If the motors do not stop at once, do not fly.
6. Before the launch, make sure again that the transmitter shows no active
   stage. The FC does not refuse a launch with channel 7 high (12.5). The
   button would then give no stage 1 in flight: the first press does
   nothing, or it is stage 2 (row 52).

### 12.5 The failure matrix

Each row says what stage 1 and stage 2 do in one case, and where that comes
from. "SITL, 2 runs" is the pinned SITL of section 12.6: the radio on
SITL's RC input port, a stand-in for the Cubie on SERIAL1 (system 1), the
default quad, 2 runs that agree unless the row says something different.
"Series" is a channel series of B-D13's reference model, played the same
way (fixture `f_radio_estop_sequences.json` at commit 30b2635; the press
rule of B-F87 came later and changed the channel output of none of the 26
series, only the fixture's `contract_sha256` line). Rows 23, 25, 43 and 70
to 76 use the fixture as decision B-D16 wrote it (30 series, commit
2a4a4c6, contract B-F93), with the baseline of 2026-11-29 (`RC_OPTIONS`
8738, `FLTMODE_GCSBLOCK` 16). "Source" is
the ArduCopter 4.7.0 source (tag `Copter-4.7.0`), read and not run. Times
are FC time from the FC's first read of the new channel value. Nothing is
Measured.

**Stage 1 from each state.**

| # | Case | Stage 1 (channel 7 high) | Stage 2 (channel 5 low) | Evidence |
| --- | --- | --- | --- | --- |
| 1 | GUIDED, the Cubie sends 2 m/s setpoints at 10 Hz and keeps sending | LAND after 0.28 s. The vehicle stops in 1.7 m and holds its position (under 0.05 m/s from 5 s on). More than 230 setpoints after the switch had no effect. It lands | Works in LAND (row 30) | SITL, 2 runs |
| 2 | GUIDED hover at 10 m, no setpoint | LAND after 0.28 s. Descent 0.50 m/s. On the ground after 20.4 s. Disarm 22.9 s after the switch, 2.5 s after the touchdown. Horizontal move 0.02 m | Works (row 31) | SITL, 2 runs |
| 3 | RTL that the pilot selected | LAND after 0.28 s. Lands | Works in RTL (row 32) | SITL, 2 runs |
| 4 | RTL from the companion-loss failsafe (B-D5) | LAND after 0.20 s. It stays LAND when the Cubie comes back (`GCS Failsafe Cleared`) | Works (row 33) | SITL, 2 runs |
| 5 | ALT_HOLD, flown with the sticks | LAND after 0.18 to 0.26 s. Lands | Works (B-F56, ALT_HOLD hover) | SITL, 2 runs |
| 6 | LOITER | The baseline's mode switch has no LOITER. Not tested | Not tested | None |
| 7 | GUIDED takeoff, in the climb (3.6 m, 1.5 m/s up) | LAND after 0.28 s. The vehicle climbs 1.3 m more, then lands. On the ground after 11.6 s | Not tested in the climb | SITL, 2 runs |
| 8 | Armed in GUIDED, takeoff asked, still on the ground | LAND after 0.28 s. The FC disarms 1.2 s after the switch. The vehicle does not leave the ground | Works on the ground (B-F57) | SITL, 2 runs |
| 9 | A LAND that runs already (a ground station asked for it) | No change. The descent goes on at 0.49 m/s. But channel 7 low after that takes the FC to the mode of the mode switch (row 20) | Works in LAND (row 30) | SITL, 2 runs |
| 10 | No position: GPS off for 25 s in ALT_HOLD | LAND after 0.28 s. LAND needs no position. No position hold: the pilot steers. With no position the FC refused GUIDED from the mode switch and stayed in LAND | Works with no position (row 35) | SITL, 2 runs (GPS stopped by a scratch RC option) |

**Stage 1 is active, then something more fails.**

| # | Case | Stage 1 | Stage 2 | Evidence |
| --- | --- | --- | --- | --- |
| 11 | The Cubie stops 1 s after stage 1 (heartbeat and setpoints) | The landing continues: `GCS Failsafe - Continuing Landing` 3.0 s after the Cubie stopped. With `FS_OPTIONS` 16 (before B-D12) the FC went to RTL and climbed 2 m | Works after it: stop after 0.20 to 0.24 s (row 33) | SITL, 2 runs with 24, 2 runs with 16 |
| 12 | The Cubie stops 2.5 s before stage 1 | Run 1: RTL first (failsafe 2.3 s after the stop), then LAND at the switch. Run 2: the failsafe came 0.8 s into the landing; the landing continued, and the descent waited 3.5 s (the FC holds a landing that is under 4 s old) | Not tested here | SITL, 2 runs (they differ by the age of the last heartbeat) |
| 13 | The radio link is lost 3 s after stage 1, and comes back 6 s later | The landing continues: `Radio Failsafe - Continuing Landing`. Still LAND when the link is back. With `FS_OPTIONS` 16 the FC went to RTL, and it stayed in RTL when the link came back with channel 7 high | Does not act during the loss (row 34) | SITL, 2 runs with 24, 2 runs with 16 |
| 14 | The low-battery failsafe (action RTL) starts 5.8 s after stage 1 | The landing continues: `Battery Failsafe - Continuing Landing`. With `FS_OPTIONS` 16 the FC went to RTL | Not tested here | SITL, 2 runs with 24, 2 runs with 16 |
| 15 | The GPS stops 2 s after stage 1 | `EKF Failsafe` 8 s later. The landing continues with no position hold. The vehicle moved 2.8 m sideways (0.75 m/s at most) with no wind. The pilot steers | Not tested here | SITL, 2 runs |
| 16 | The GPS stops in a GUIDED hover, no stage 1 | The FC lands by itself 8.1 s later (`EKF Failsafe: changed to Land Mode`). Stage 1 after that changes nothing | Works: stop after 0.28 to 0.32 s (row 35) | SITL, 2 runs |
| 17 | The landing crosses the FC fence (80 m from home; the pilot pushed the pitch stick) | The FC goes to RTL at once: `Circle fence breached`. Channel 7 is still high. After channel 7 low and high again the FC is in LAND, and it stays there (12 s seen) | Not tested here. It does not depend on the mode | SITL, 2 runs. A stage 1 that comes after the fence action: rows 68 and 69 |
| 18 | Full throttle stick in the landing | No effect with `PILOT_THR_BHV` 0. With bit 1 set (value 2) the FC went to LOITER 0.44 s after the stick | Not tested here | SITL, 2 runs each |
| 19 | Roll stick at 1800 us for 4 s in the landing | The vehicle moves at 0.76 m/s (2.9 m). It stops when the stick is back (0.04 m/s after 3 s). The descent goes on | Not tested here | SITL, 2 runs |

**Stage 1 does not hold itself.** The FC acts on the change of channel 7,
one time (12.1).

| # | Case | Stage 1 | Stage 2 | Evidence |
| --- | --- | --- | --- | --- |
| 20 | Channel 7 goes low again in the landing; mode switch at GUIDED; the Cubie alive and silent, as the mission is after T20 | GUIDED 0.48 s later. The vehicle stops its descent and hovers in GUIDED (20 s seen, armed). Nothing brings it down but the pilot | Works in GUIDED (row 31) | SITL, 2 runs |
| 21 | The same, and the Cubie sends setpoints again (a faulty Cubie; the mission does not) | GUIDED 0.48 s later. The vehicle follows the setpoints: 2.0 m/s after 5 s | Works in GUIDED | SITL, 2 runs |
| 22 | The same, and the Cubie stopped before (`GCS Failsafe - Continuing Landing` seen) | GUIDED 0.40 to 0.44 s later. The vehicle hovers in GUIDED with no Cubie (20 s seen). No RTL: the companion-loss failsafe acts one time, when it starts (B-F34) | Works in GUIDED | SITL, 2 runs |
| 23 | The transmitter restarts 2 s after press 1, before the latch is on its card (`tx_restart_stage_1_lost`). Since B-D16 it comes back in stage 1: channel 7 high in the first frame, as before the loss | The landing continues in the loss (`Radio Failsafe - Continuing Landing`) and after it. No mode but LAND for the 6 s and 12 s that the runs went on after the return; the vehicle still went down (from 12 m). Before B-D16 the series came back with channel 7 low: GUIDED 0.48 s after the link was back, the vehicle hovered, and a new press gave LAND again after 0.28 s | Channel 5 high in the first frame back stops nothing. The press 4 s after the restart is the first press since the start: no stage 2, channel 5 stays high | Series, 2 runs (B-D16 fixture); before B-D16: series, 2 runs |
| 24 | The transmitter restarts 8 s after press 1, or is switched off and on, and comes back with channel 7 high (`tx_restart_stage_1_kept`, `tx_off_and_on_stage_1`) | The landing continues in the loss and after it. The vehicle lands and the FC disarms | Channel 5 high in the first frame back stops nothing | Series, 2 runs each |
| 25 | The transmitter restarts in a GUIDED flight with no stop (`tx_restart_idle`). Since B-D16 it comes back in stage 1: channel 7 high where it was low | Asked by the restart. RTL in the loss (`Radio Failsafe`). When the link is back: `Radio Failsafe Cleared`, then LAND 0.24 to 0.26 s after the FC read channel 7. The vehicle lands where it is. Before B-D16 the FC stayed in RTL after the loss and landed at home | Channel 5 high in the first frame back stops nothing and arms nothing | Series, 2 runs; the slow test `test_bd13_..._fixture[tx_restart_idle]`, 3 runs |
| 26 | The pilot moves the mode switch in the landing (`mode_switch_moved_in_stage_1`; also in an ALT_HOLD flight) | The FC goes to the mode of the new position 0.18 s later: ALT_HOLD, then RTL. Channel 7 stays high. LAND does not come back | Works in each mode | Series, 2 runs; SITL, 2 runs |
| 27 | A MAVLink mode command after stage 1, with `FLTMODE_GCSBLOCK` 16 (B-D15): GUIDED, and RTL, from the Cubie's system ID and from a ground station | GUIDED is refused from both IDs (`Mode change to Guided failed: GCS entry disabled (FLTMODE_GCSBLOCK)`, `COMMAND_ACK` failed). LAND stays and the descent goes on (6.0 m to 5.6 m in the 2 s after the command). RTL from either ID: the FC obeys, and the landing ends. LAND over MAVLink then passes from either ID. Before B-D15 (no line, firmware default 0) GUIDED from either ID ended the landing, and the vehicle hovered in GUIDED | Works in each mode | SITL, 2 runs (2026-11-29, the baseline of this date); the slow test `test_bd15_...`, 3 runs; with 0: 1 run, and the runs of B-F69 |
| 28 | A MAVLink mode command from the Cubie's system ID to each other mode, in a stage 1 landing at 20 m, with the baseline | 13 modes end the landing: STABILIZE, ACRO, ALT_HOLD, LOITER, CIRCLE, DRIFT, SPORT, POSHOLD, BRAKE, AVOID_ADSB, GUIDED_NOGPS, SMART_RTL and ZIGZAG. In this state the FC refused AUTO, FLIP, AUTOTUNE, THROW, FLOWHOLD, FOLLOW, SYSTEMID and TURTLE (`init failed`) and AUTO_RTL (no return path); GUIDED is refused by the mask. Other bits of `FLTMODE_GCSBLOCK` can block each of the 13; RTL and LAND have no bit (contract B-F91). Before B-D15 this row held the scratch run of the GUIDED bit, which is row 27 now | Not tested here | SITL, 1 run (scratch) |
| 29 | A faulty Cubie sends `RC_CHANNELS_OVERRIDE` as system 1 on SERIAL1, and a ground station the same as system 255: channel 7 low, channel 5 high, 5 Hz each (B-F59). With `RC_OPTIONS` 8738 (B-D14) | **Acts.** The FC reads the radio, not the override: LAND 0.26 s after the FC read channel 7, and LAND stays while the overrides run. Before B-D14 (8736): **blocked**. The FC read 1000 us on channel 7 and stayed in GUIDED, and the radio acted 3.06 s after the last override. An override that starts in a landing then ended it (GUIDED after 0.5 s) | **Acts**: motor outputs at the stop value 0.28 to 0.30 s after the FC read channel 5. With 8736: blocked, the motors ran, and they stopped 3.08 s after the last override. On the ground in ALT_HOLD with the arm switch low, an override of channel 5 from system 1 arms nothing; with 8736 the FC armed 0.26 s after the first override | SITL, 2 runs each way (scratch, 2026-11-29); the slow test `test_bd14_...`, 3 runs. The override from system 255 is dropped in both cases (`MAV_GCS_SYSID` 1) |

To ask for LAND a second time, channel 7 must go low and high again. A low
pulse of 0.3 s gave LAND again 0.6 s after the start of the pulse, after a
mode command had ended the landing. In a landing that still ran, the same
pulse cost 0.1 s in GUIDED and no height (SITL, 2 runs each).

**Stage 2.**

| # | Case | Stage 1 | Stage 2 (channel 5 low) | Evidence |
| --- | --- | --- | --- | --- |
| 30 | In a stage 1 landing, at 6 m | Was active | Motor outputs stop after 0.28 to 0.32 s. On the ground 1.4 s after the switch, at 9.7 m/s. `Disarming motors` 5.4 s after the switch, 5.0 s after the stop | SITL, 2 runs |
| 31 | From a GUIDED hover at 10 m, with no stage 1 | Not used | Stop after 0.28 to 0.32 s. On the ground after 1.9 s, at 11.8 m/s. Disarm 5.4 s after the switch | SITL, 2 runs; series `arm_switch_stop`, 2 runs |
| 32 | In RTL that the pilot selected | Not used | Stop after 0.26 to 0.32 s | SITL, 2 runs |
| 33 | In a landing, after the Cubie stopped | Was active | Stop after 0.20 to 0.24 s | SITL, 2 runs |
| 34 | In a radio failsafe: in RTL, and in a stage 1 landing | Does not act in the loss either (row 37) | **Does not act.** The motors ran for the 5 s tested. 0.30 s after the link was back with channel 5 low, they stopped. Nothing gives a motor stop in a link loss | SITL, 2 runs each |
| 35 | No position: in the landing of an EKF failsafe | Changed nothing | Stop after 0.28 to 0.32 s | SITL, 2 runs |
| 36 | Channel 5 low 0, 50, 200 and 500 ms after channel 7 high; 0 is the same RC frame | LAND 0.22 to 0.24 s after channel 7 in each case | Stop 0.26 to 0.30 s after channel 5 in each case. Disarm 5.0 s after the stop. Nothing is lost, and the order in one frame does not matter | SITL, 2 runs each |
| 37 | A stage 1 switch that moves in a radio failsafe (the FC is in RTL) | Nothing in the loss. LAND 0.32 s after the link is back | Not used | SITL, 2 runs |
| 38 | Press 1, then press 2 or the arm switch (`stage_1_then_stage_2`, `stage_1_then_arm_switch`, `stage_2_arm_switch_cycled`, `double_tap`, `stage_1_short_tap`) | LAND 0.28 to 0.30 s after channel 7 | Stop 0.28 to 0.30 s after channel 5. A double tap leaves channel 5 high: a landing only | Series, 2 runs each |
| 39 | A short pulse on one channel | Channel 7 high for 100 and 160 ms: nothing. For 300 ms: LAND for 0.5 s, then GUIDED again | Channel 5 low for 100 and 160 ms: nothing. For 300 ms: the motors stop for 0.3 s and start again; the vehicle lost 7 m from a 20 m hover | SITL, 2 runs |

**On the ground, and at power-on.**

| # | Case | What the FC does | Evidence |
| --- | --- | --- | --- |
| 40 | Channel 7 high when the FC gets power | LAND 2.7 s after the start. No arm in LAND (`Arm: Land mode not armable`). The pre-arm check stays good. When the mode switch moves to GUIDED the FC goes to GUIDED, a MAVLink arm passes, and the vehicle flew with channel 7 high. The first low-to-high change in flight then gave LAND | SITL, 2 runs |
| 41 | Channel 7 goes high on the ground, disarmed | LAND. The arm switch and a MAVLink arm are refused. A forced MAVLink arm passes, and the FC disarms again 2 s later. When the mode switch moves, the FC leaves LAND: in GUIDED a MAVLink arm passes, in ALT_HOLD the arm switch arms. Channel 7 at the middle does nothing, and high to middle ends LAND | SITL, 2 runs |
| 42 | After a stage 1 landing: channel 7 low again, mode switch still at GUIDED, arm switch high, throttle low | GUIDED 0.5 s later. A MAVLink arm then passes | SITL, 2 runs |
| 43 | The transmitter comes on with the arm switch high; the FC is disarmed in ALT_HOLD and saw channel 5 low before (`power_on_arm_high`). Since B-D16 channel 7 is high in the first frame too | **The FC still arms.** `Arming motors` and LAND come in the same heartbeat, 0.34 to 0.36 s after the first frame: channel 5 acts first (the arm in ALT_HOLD), then channel 7. In LAND on the ground the FC disarms 2.0 s after the arm (`Disarming motors`). The motor outputs stayed at the stop value in both runs. Source: after an arm the motors wait 2 s (`ARMING_DELAY_SEC`), and LAND disarms a landed vehicle when the motors reach ground idle (`ModeLand`), so the disarm comes before the idle. Before B-D16 (channel 7 low): armed in ALT_HOLD, the motors turned at idle 2 s later, and the FC disarmed 10 s after the arm with the throttle low (B-F57) | Series, 2 runs each way |
| 44 | The reset after both stages (`reset_on_the_ground`): channel 7 low 8.9 s after the stop, channel 5 high 4.5 s later, mode switch at GUIDED | The FC disarmed 5.0 s after the stop. At the reset it goes to GUIDED and stays disarmed. Channel 5 high does not arm (`Arm: Guided mode not armable`) | Series, 2 runs |
| 45 | A press on the ground with the arm switch low, and saved latches at power-on (`ground_button_test`, `power_on_latches_saved`) | LAND 0.2 to 0.3 s after channel 7 high. ALT_HOLD 0.5 s after channel 7 low. Disarmed all the time | Series, 2 runs each |
| 46 | The order of the reset, channel 7 high and channel 5 low before | Channel 7 low, then channel 5 high: in ALT_HOLD the FC arms; in GUIDED it does not, and a MAVLink arm passes. Channel 5 high first, or both in one frame: the FC refuses the arm in LAND and does not try again when LAND ends. The arm switch must go low and high one more time. No order arms the FC in GUIDED by itself | SITL, 2 runs |

**Single failures.** One thing fails; does each stage still work?

| # | Failure | Stage 1 | Stage 2 | Evidence |
| --- | --- | --- | --- | --- |
| 47 | The Cubie stops, hangs or restarts | Works | Works | Rows 4, 11, 33 |
| 48 | Wi-Fi is lost | Works. Wi-Fi is not in the path of either stage | Works | By design (B-D6); no test needs Wi-Fi |
| 49 | The Cubie's software sends what its code can send, at a wrong time: setpoints, an RTL request, a LAND request | Setpoints and a LAND request do nothing in LAND. An RTL request ends the landing (row 27). The mission sends RTL only while its newest snapshot says GUIDED ([M10]), so this needs the request and the press inside one snapshot age | Works | Row 1, row 27; the mission code |
| 50 | The Cubie's software sends frames that no code of ours sends: an RC override, a GUIDED mode command, a mode command to another mode, a parameter write | An RC override has no effect (row 29, `RC_OPTIONS` 8738, B-D14). A GUIDED command is refused (row 27, `FLTMODE_GCSBLOCK` 16, B-D15). A command to RTL or to one of the 13 modes of row 28 still ends the landing. A parameter write was not tested: no test here writes a parameter, and a write can change both lines | An RC override has no effect (row 29). Overrides from system 1 still count as a sign of life of the Cubie and, by the source, as a new radio frame (contract B-F90) | Rows 27 to 29 |
| 51 | The stop button or its logic is dead: channel 7 never goes high | Lost. The mode switch still gives RTL | Works from the arm switch | Rows 31, 32 |
| 52 | Channel 7 is high already at the launch | Lost, and the FC does not show it (row 40). With the logic of B-D13 the next press after a release is then stage 2. When stage 1 came from the transmitter's start (B-D16) or from its card, the first press since that start is the tap and gives nothing (B-F93) | Works | Row 40 |
| 53 | Channel 7 goes low in the landing: a logic fault; before B-D16 also a transmitter restart less than 5 s after press 1 | Lost: rows 20 to 22. A new low-to-high change gives it again. Since B-D16 a restart with the arm switch high brings channel 7 back high, and LAND held (rows 23 and 76) | Works | Rows 20 to 23, 76 |
| 54 | The arm switch is stuck at "armed": channel 5 never goes low | Works. The FC disarms by itself after the landing | Lost | Row 2 |
| 55 | Channel 5 goes low by a fault, for 0.2 s or more | Not needed | It acts: the vehicle falls. Under 0.2 s nothing happens (row 39) | Row 39 |
| 56 | The radio link is lost | A landing that runs continues. A new stage 1 cannot start: the FC flies RTL | Lost for the time of the loss (row 34) | Rows 13, 34, 37 |
| 57 | The receiver sends wrong values on a link loss (channel 5 low, or the last values with a good flag) | A wrong high on channel 7 is a landing | A wrong low on channel 5 is a fall. Held values mean no radio failsafe | Bench only (12.7, step 12). B-F77 reads the ExpressLRS source as "no frames"; that is not Measured |
| 58 | The FC loses power or restarts in flight | Lost | Lost. The motors have no command while the FC is down. After its start the FC is disarmed. Option 165 sets the stop flag at each FC start, and the first read of a high channel 5 is taken with no action (4.7.0 source, `RC_Channel::init_aux` and `init_position_on_first_radio_read`; SITL at power-on, B-F56). So with the arm switch high the stop stays active, and no arm passes until channel 5 goes low one time. What 4.7.0 does after a watchdog restart in flight (it can keep the armed state) was not read | Not tested in flight. Source and B-F56 for the FC start. This row is still open |
| 59 | The GPS or the position estimate is lost | Works: LAND needs no position (rows 10, 15) | Works (row 35) | Rows 10, 15, 16, 35 |
| 60 | The battery is low or critical | Works. The low-battery failsafe (RTL) does not end a landing (row 14). The critical failsafe is a landing itself | Works | Row 14; critical: source only |
| 61 | The fence is crossed in the landing | Lost: the FC goes to RTL (row 17) | Works | Row 17 |
| 62 | The pilot moves the mode switch in the landing | Lost (row 26) | Works | Row 26 |

**Rows added in the follow-up of 2026-11-29.** The same SITL setup. Rows 64
to 67 are scratch series; they are not in the fixture.

| # | Case | Stage 1 | Stage 2 | Evidence |
| --- | --- | --- | --- | --- |
| 63 | Both stages from the button, then the transmitter restarts 8 s after stage 2 and comes back with channel 5 low and channel 7 high (`tx_restart_stage_2_kept`) | LAND 0.28 s after channel 7 | Stop 0.28 s after channel 5. The FC disarmed 5.0 s after the stop, before the loss. In the loss: `Radio Failsafe - Disarming`. After the loss nothing changed: disarmed, motors stopped | Series, 2 runs |
| 64 | A stage 2 latch that is lost, link back inside the 5 s, before B-D16. Stage 2 in a GUIDED hover at 10 m; the radio failsafe starts 0.5 s later, in the fall; the link is back 2 s, or 4 s, after the stop command with channel 5 high and channel 7 low. Since B-D16 the Pocket brings channel 7 back high in this case: rows 71 to 74 | Not used | **The motors start again**, 0.28 to 0.30 s after the link is back. The FC is still armed, and it is in RTL from the radio failsafe. In SITL the vehicle had hit the ground at 11.8 m/s; it took off again and flew RTL (it rose to 9.6 m in the 15 s that the run went on) | SITL, 2 runs each |
| 65 | The same (before B-D16), and the radio failsafe starts 3 s after the stop, with the vehicle on the ground; link back 4 s after the stop | Not used | **The motors start again**, 0.30 s after the link is back. The failsafe did not disarm: the FC had not taken the stopped vehicle for landed (`Radio Failsafe`, RTL). The motors ran for 11.4 s; the vehicle rose 0.5 m, came down, and the FC disarmed | SITL, 2 runs |
| 66 | The same (before B-D16), link back 7 s after the stop (failsafe 0.5 s and 3 s after the stop) | Not used | The motors stay stopped. The FC disarmed 5.0 s after the stop, in the radio failsafe: the disarm time of the stop runs in a failsafe too. Channel 5 high after that does not arm (`Arm: RTL mode not armable`) | SITL, 2 runs each |
| 67 | A LAND slot on the mode channel (`FLTMODE5` 9, scratch value): channel 6 to the slot and channel 7 high, 14, 60 and 160 ms apart, in both orders; then both back, in both orders | One mode change to LAND each time, 0.20 to 0.27 s after the first of the two channels. No other mode between. Back: one change to GUIDED. The FC saw the two changes 0 to 20, 40 to 60 and 140 to 160 ms apart | Not used | SITL, 2 runs each gap, speedup 1 |

**Rows added after the review of PR #17 (B-F86).** A fence action first,
then stage 1 while the vehicle is still outside the fence. The fence radius
was 30 m in the scratch defaults. The pilot crossed the fence in ALT_HOLD
with the pitch stick, because in GUIDED the FC stops at the fence by itself.

| # | Case | Stage 1 | Stage 2 | Evidence |
| --- | --- | --- | --- | --- |
| 68 | The fence action (RTL) came first; stage 1 0.2 s later, 6 m outside the fence; `FENCE_OPTIONS` 0 (the baseline) | LAND 0.26 s after the FC read channel 7 (`Manual recovery started`). It stayed LAND (12 s seen), landed there, and the FC disarmed | Not used | SITL, 2 runs |
| 69 | The same with `FENCE_OPTIONS` 1 (bit 0; not the baseline) | **Refused**, two times: `Mode change to Land failed: in fence recovery`. The mode stayed RTL | Works: stop 0.26 to 0.30 s after channel 5 low, in RTL | SITL, 2 runs; the reviewer's run gave the same |

So a transmitter that restarts after stage 2 and comes back with channel 5
high can start the motors of a vehicle that fell, if the link is back
less than 5 s after the stop. After 5 s the FC is disarmed, and nothing
starts. With the Pocket of B-D13 this needs stage 2 from the button, a lost
latch (a restart less than 5 s after stage 2, B-F81), and a transmitter that
is back on the air inside the same 5 s. Stage 2 from the arm switch is not
in this case: the switch stays low over a restart.

Since B-D16 the Pocket brings channel 7 back high in this case too, so the
FC stays in LAND instead of going to RTL (rows 71 to 74). LAND does not stop
the motors. They start again when the link is back before the FC has taken
the fallen vehicle for landed: on the ground they ran for 3.0 to 3.9 s, up
to 1522 us, before LAND disarmed (row 72). Hover is about 1550 us. When the
link was back in the fall, they started in the fall, did not stop it, and
ran 4.1 s from the restart (row 74). The vehicle did not fly away in any
run, as it did in RTL (row 64). The pilot's rule closes the case: after
stage 2 from the button, also set the arm switch to disarmed (row 75).

**Rows added for decision B-D16, 2026-11-29.** The new series of the
fixture (B-F93) and three scratch variants of `tx_restart_stage_2_lost`
with an earlier link return, played as above. Contract finding B-F97.

| # | Case | Stage 1 | Stage 2 | Evidence |
| --- | --- | --- | --- | --- |
| 70 | Power-on on the ground with the arm switch high, then the reset (`power_on_arm_high_then_reset`): channel 5 low 2 s after the start, channel 7 low at 8.0 s, channel 5 high at 12.0 s; mode switch at ALT_HOLD | LAND at the start, as row 43. At the reset: ALT_HOLD 0.40 to 0.50 s after the FC read channel 7 low. Disarmed | Channel 5 low 2 s after the start: the outputs stay at the stop value, and the FC disarms 4.9 s after its arm (on the ground the time since the arm counts). After the reset, channel 5 high arms in ALT_HOLD 0.22 to 0.24 s after the read: the pilot's normal arm, no new stage 1. Idle 2.0 s later; disarm 9.9 s after the arm with the throttle low | Series, 2 runs |
| 71 | Both stages from the button, then a restart 1.4 s after stage 2; the link is back 5.4 s after the stop with channel 5 high and channel 7 high (`tx_restart_stage_2_lost`, the fixture's times) | LAND 0.22 to 0.24 s after channel 7. `Radio Failsafe - Continuing Landing` in the fall | Stop 0.22 to 0.24 s after channel 5; the vehicle hit the ground at 10.9 m/s. The FC disarmed 5.0 s after the stop, 0.16 to 0.18 s before the link was back. Then `Arm: Land mode not armable`; the motors stay stopped. The margin depends on the restart time of a real transmitter | Series, 2 runs |
| 72 | The same, link back 2 s after the stop command; the vehicle is on the ground (scratch variant) | LAND all the time | **The motors start again**, 0.34 s after the FC read channel 5 high. The vehicle stays on the ground. The outputs rose to 1522 us about 0.8 s after the start (2 runs with an output record), then held near 1160 us. LAND disarmed the vehicle 3.0 s (3 runs) and 3.9 s (1 run) after the start | SITL, 4 runs |
| 73 | The same, link back 4 s after the stop command (scratch variant) | LAND all the time | The FC disarmed 0.32 to 0.34 s after it read channel 5 high (`Disarming motors`, 4.1 s after the stop). No output above the stop value was seen (50 Hz) | SITL, 2 runs |
| 74 | The same from a hover at 30 m, link back 2 s after the stop command, in the fall (scratch variant) | LAND all the time | **The motors start again** in the fall, about 5 m above the ground, 0.34 s after the read. They do not stop the fall: the vehicle hit the ground 0.3 s later at 15.1 m/s. The outputs peaked at 1801 to 1802 us; the vehicle bounced once; the motors ran 4.1 s from the restart, then LAND disarmed | SITL, 2 runs |
| 75 | The same as row 71 with the arm switch set to disarmed after the siren (`tx_restart_stage_2_lost_arm_low`), link back 5.4 s (the fixture) and 2 s (scratch variant) after the stop: channel 5 low and channel 7 low | Channel 7 low where it was high: the FC leaves LAND for GUIDED (the mode switch), 0.44 s (5.4 s case) and 0.52 s (2 s case) after its read | The motors stay stopped. At 5.4 s the FC was disarmed already. At 2 s it was in GUIDED, armed, with the outputs at the stop value, until it disarmed 5.0 s after the stop | Series, 2 runs; SITL, 2 runs |
| 76 | A watchdog restart 1 s after press 1: no frames for 0.3 s, then channel 7 high again (`tx_watchdog_restart_stage_1`) | Gap as a radio failsafe (throttle channel): `Radio Failsafe - Continuing Landing` 0.02 to 0.04 s after the gap started, `Radio Failsafe Cleared` 0.02 to 0.04 s after the return. LAND held; the descent waited about 3 s (a landing under 4 s old). Gap as held frames (SITL repeats the last values): no message, no mode change, the descent went on at 0.5 m/s. A real gap of 0.3 s is shorter than `RC_FS_TIMEOUT` (1 s), so the FC makes no radio failsafe (source, `Copter::read_radio`): the second play is the closer one | Channel 5 high before and after: nothing | Series, 2 runs each way |

**The other series of the fixture.** The fixture had 26 series then. 16 are
in the rows above. The other 10 were played on 2026-11-29 in the follow-up,
2 runs each; each pair agreed. Since B-D16 the fixture has 30 series: three
changed their channels (rows 23, 25 and 43), four are new (rows 70, 71, 75
and 76), and the other 23 did not change (B-F93).

| Series | What the FC did | Same as row |
| --- | --- | --- |
| `flight_no_press` | Nothing. GUIDED hover at 10 m for the 5 s of the series and 40 s more | None |
| `stage_1_press` | LAND 0.28 s after channel 7. On the ground 20.7 s after it, disarm 2.1 s later | 2 |
| `tap_then_early_hold` | The same as `stage_1_press`: channel 5 stays high, a landing only | 2, 38 |
| `first_press_held` | The same as `stage_1_press` | 2, 38 |
| `second_press_too_short` | The same as `stage_1_press` | 2, 38 |
| `second_press_across_lockout` | LAND 0.28 s after channel 7. Stop 0.28 s after channel 5 went low (6.6 s after stage 1). Disarm 5.0 s after the stop | 30, 38 |
| `reset_blocked_by_throttle` | LAND, then the stop 0.30 s after channel 5 low. Disarm 5.0 s after the stop. Channel 7 stays high: the FC stays in LAND, disarmed | 30, 38 |
| `reset_blocked_by_button` | The same, with the throttle low | 30, 38 |
| `power_on_arm_low` | Nothing. ALT_HOLD, disarmed | None |
| `power_on_button_stuck` | LAND 0.3 s after the link is back. Disarmed all the time | 45 |

### 12.6 SITL results (simulated, Provisional)

**Stage 1 and the failure matrix, 2026-11-29.** Pinned SITL 4.7.0,
`copter.parm`, the default quad, speedup 2 (speedup 1 for the timing rows
36 and 39). The defaults file had these baseline lines: the radio lines
(`FLTMODE_CH`, `FLTMODE1` to `FLTMODE6`, `RC5_OPTION` to `RC8_OPTION`,
`ARMING_RUDDER`, `DISARM_DELAY`, `PILOT_THR_BHV`, `GUID_TIMEOUT`,
`GUID_OPTIONS`, `ARMING_SKIPCHK`, `FS_THR_ENABLE`, `FS_THR_VALUE`,
`RC_FS_TIMEOUT`), the five companion-loss lines with `FS_OPTIONS` 24, the
RTL and LAND lines of section 3.8 and the speed lines of section 3.14. The
fence row had the six fence lines too. The full baseline was not loaded: the
battery, sensor and tuning lines change how SITL itself runs (section 10).

The radio was SITL's own RC input port (UDP, not MAVLink), with the arm
switch on channel 5, the mode switch on channel 6 and the stage 1 switch on
channel 7. A stand-in for the Cubie on SERIAL1 sent the heartbeat of
fc_link (system 1, component 191) and, where the row says so, velocity
setpoints at 10 Hz with fc_link's type mask. A ground station (system 255)
on SERIAL0 armed the vehicle and asked for the takeoff. A radio failsafe was
made with the throttle channel at 900 us (below `FS_THR_VALUE`); a
transmitter that sends nothing was played the same way, because this SITL
setup has no "no frames" input. The GPS was stopped with a scratch RC option
(`RC9_OPTION` 65) in the defaults file. No run wrote a parameter. The
scratch scripts are not in the repo.

The results are rows 1 to 46 and 63 to 67 of section 12.5, and its table of
the other fixture series. Each case has 2 runs, and each pair of runs
agreed except row 12. The numbers of a stage 1 landing
from the search altitude:

| Item | SITL value |
| --- | --- |
| From the FC's read of channel 7 to LAND | 0.18 to 0.28 s |
| Descent rate from 10 m | 0.50 m/s (`LAND_SPD_MS` 0.5; `LAND_ALT_LOW_M` is 10 m by default, so the slow rate holds from 10 m down) |
| From the switch to the ground, from 10 m | 20.4 s |
| From the touchdown to `Disarming motors` | 2.4 to 2.5 s |
| Horizontal move in the landing, no stick, no wind | 0.02 m from a hover; 1.7 m to stop from 2 m/s |
| Horizontal speed with the roll stick at 1800 us | 0.76 m/s |
| A failsafe that starts in the first 4 s of the landing | The descent waits until the landing is 4 s old (3.5 s seen) |

The default quad of SITL is not this airframe, and SITL had no wind. A
faster landing is possible with `LAND_ALT_LOW_M` below the search altitude
(the FC then goes down at `WP_SPD_DN`, 1.0 m/s, to that height). That was
not tested and is not set.

`test_f_emergency_stop.py` keeps one flight as a slow SITL test
(`test_bd12_sitl_stage1_lands_from_guided_and_the_landing_continues_without_the_companion`):
the LAND switch in a GUIDED hover, fc_link's own heartbeat stops, the
landing continues, the FC disarms on the ground. It passed 3 times on
2026-11-29 (64 to 65 s each). It failed 2 times on purpose, against a
changed copy of the file: with `FS_OPTIONS` 16 the FC said `GCS Failsafe`
and not `Continuing Landing`, and with `RC7_OPTION` 0 the mode stayed
GUIDED.

**The slow tests after the review of PR #17 (B-F86).** The file had four
slow SITL tests then, and has six since B-D14 and B-D15 (below). Each one
plays the radio on SITL's RC input port, with the same baseline lines in
the defaults file: the switch lines, the radio lines, `RC_OPTIONS`, the
radio failsafe lines, the five companion-loss lines and `FENCE_OPTIONS`.
Since B-D15 the radio lines include `FLTMODE_GCSBLOCK`. Each bound on a time is on the FC's own clock (the
`time_boot_ms` of `RC_CHANNELS` and the `time_usec` of `SERVO_OUTPUT_RAW`).
Wall-clock waits are left only as guards against an FC that stopped.

| Test | What it pins | Run time, 3 runs |
| --- | --- | --- |
| `test_bd10_sitl_arm_switch_gates_the_companion_arm_and_stops_the_motors_in_flight` | Stage 2, as before. It was on `RC_CHANNELS_OVERRIDE` without the companion-loss lines | 71.4 s each |
| `test_bd12_sitl_stage1_lands_from_guided_and_the_landing_continues_without_the_companion` | Stage 1, as above | 65.3 s each |
| `test_bd13_sitl_the_fc_follows_a_series_of_the_transmitter_fixture[stage_1_then_stage_2]` | New. Press 1, then press 2: LAND after channel 7 goes high, motor outputs at the stop value after channel 5 goes low, and they stay there | 60.3 s each |
| `test_bd13_sitl_the_fc_follows_a_series_of_the_transmitter_fixture[tx_off_and_on_stage_1]` | New. Press 1, then the transmitter is off and on: the landing continues through the gap (`Radio Failsafe - Continuing Landing`), channel 5 high in the first frame back stops nothing, and the FC shows no mode but LAND | 62.4 s each |

The new test reads its two series from the fixture by name and asserts what
the FC does at each channel change of the series. It holds no time of the
series, so a new press timing in the fixture does not break it. If a series
loses its channel 7 change, its channel 5 change or its gap, the test fails
and says which. Negative controls, each against a changed copy of the file
(1 run each): with `RC7_OPTION` 0 the stage 1 test and both series fail;
with `FS_OPTIONS` 16 the stage 1 test and the off-and-on series fail, and
the two-press series passes; with `RC5_OPTION` 0 the stage 2 test and the
two-press series fail. The slow test of B-D5 passes with the 133-line file
(61.7 s).

Debts that stay: the whole file is not the defaults file of a slow test
(its battery, sensor and tuning lines change how SITL runs, section 10); a
gap in a series is played as a radio failsafe by the throttle channel; and
24 of the 26 series are still shown by scratch runs only (12.5).

**The slow tests of B-D14 and B-D15, 2026-11-29.** Two new tests, with the
same defaults lines as above (`RC_OPTIONS` 8738, `FLTMODE_GCSBLOCK` 16). A
stand-in for a faulty Cubie on SERIAL1 sends fc_link's heartbeat (system 1,
component 191) at 1 Hz and the frames that no code of ours sends. A ground
station on SERIAL0 is system 255. After the change of the two lines the
four older slow tests passed again (71.5, 64.6, 60.3 and 62.4 s), and so
did the slow test of B-D5 (62.0 s).

| Test | What it pins | Run time, 3 runs |
| --- | --- | --- |
| `test_bd14_sitl_rc_overrides_from_the_cubie_and_a_ground_station_block_no_stage` | On the ground in ALT_HOLD with the arm switch low, an override of channel 5 to high from system 1 arms nothing, and the FC reads channel 5 low. In a GUIDED hover, overrides from system 1 and system 255 (channel 7 low, channel 5 high, 5 Hz) do not block stage 1 (LAND within 1 s of the FC's read, and LAND stays) or stage 2 (motor outputs at the stop value within 1 s; the FC disarms after half of `DISARM_DELAY`) | 60.8, 60.7, 60.7 s |
| `test_bd15_sitl_mavlink_cannot_select_guided_and_the_mode_switch_can` | GUIDED over MAVLink is refused from system 1 and from system 255 (a command, and a `SET_MODE` message) on the ground, in RTL and in a stage 1 landing, with the FC's message and a failed `COMMAND_ACK`. The landing stays and goes down. The mode switch selects GUIDED on the ground and in flight. RTL and LAND over MAVLink pass from both IDs | 55.6, 55.6, 55.7 s |

Negative controls, scratch, against a changed copy of the lines. With
`RC_OPTIONS` 8736 (2 runs): the override of channel 5 armed the vehicle
0.26 s after it started, stage 1 and stage 2 were blocked, and the radio
acted 3.06 s (LAND) and 3.08 s (stop) after the last override. With
`FLTMODE_GCSBLOCK` 0 (1 run): GUIDED passed from both IDs on the ground and
in the landing, and the vehicle hovered in GUIDED. The first run of the
B-D15 test failed on a text match of the test itself (the FC writes
"Guided", not "GUIDED"); the test was fixed before the three runs above.

**The series of decision B-D16, 2026-11-29.** The seven changed and new
series of the fixture (B-F93), 2 runs each, and three scratch variants of
`tx_restart_stage_2_lost` with an earlier link return (2 to 4 runs each).
The defaults lines are those of the slow tests above. The radio was SITL's
RC input port. A flight series started from a GUIDED hover (10 m; 12 m for
`tx_restart_stage_1_lost`, 30 m for the variant in the fall) with the
throttle stick at centre. A ground series started disarmed in ALT_HOLD, and
the transmitter's power-on was played as a radio failsafe of 3 s by the
throttle channel. A gap was a radio failsafe by the throttle channel, as
before; the watchdog series was also played with held frames. The results
are rows 23, 25, 43 and 70 to 76 of 12.5, and contract finding B-F97. The
scratch scripts are not in the repo.

The slow test `test_bd13_sitl_the_fc_follows_a_series_of_the_transmitter_fixture`
has a third case since B-D16: `tx_restart_idle`. Its only channel 7 rise is
the first frame after the gap, so the test fails at its own check of the
series if a later fixture loses B-D16 (checked with a changed copy of the
series, no SITL needed). It passed 3 times (61.7 s each).
`tx_restart_stage_1_lost` was not added: for the FC it is the same series
as `tx_off_and_on_stage_1` (press 1, a gap, channel 7 high again), and the
test's check of the series cannot see a lost latch in it, because its press
already gives the rise.

**The mission when the FC goes to LAND under it.** From the mission code
(`mission.py`, contract section 4): in a flying state the mission sees a
mode that is not GUIDED and goes to `ABORT` (T20, event `failsafe:mode`),
then to `RETURN` (T21), then to `LAND` (T23, because the mode is LAND). It
asks the FC for RTL only while its newest snapshot says GUIDED ([M10]), so
it asks for nothing. Guidance sends no setpoint while the mode is not
GUIDED ([G10]).

One closed-loop harness flight showed it (S1, probe seed 3803085710,
speedup 2, 1 job, 2026-11-29). It is a scratch run: the committed harness
has one switch channel (B-F58), so a scratch script patched the harness
pilot in its own process, as on 2026-11-28, and added channel 7. The pilot
set channel 7 high 5.0 s after the mission entered `ENGAGED`:

| Time after the switch | What happened |
| --- | --- |
| 0.10 to 0.30 s | The companion sent 3 more velocity setpoints. They had no effect |
| 0.35 s | `ENGAGED` to `ABORT` (`failsafe:mode`) |
| 0.36 s | `ABORT` to `RETURN`. No RTL request |
| 0.40 s | `RETURN` to `LAND`. The FC is in LAND at 11.6 m |
| 25.0 s | On the ground |
| 26.0 s | The FC is disarmed. The mission state is `LAND`. The recording replays |

A second scratch flight took channel 7 low again 4 s after the switch (the
latch-lost case, row 20). The FC went back to GUIDED. The mission stayed in
`LAND`. Guidance then sent a zero-velocity setpoint at 10 Hz, as [G10] says
for an exit state with the FC in GUIDED. The vehicle stayed in GUIDED,
armed and in the air, for the 88 s until the run ended. The mission's
flight-time and battery limits (T17) do not apply in `LAND`. So in this
case only the pilot or an FC failsafe brings the vehicle down.

**Stage 2, 2026-11-28 (B-D10).** Pinned SITL 4.7.0, `copter.parm`, the
default quad, speedup 2. Each case has 2 runs, and the 2 runs agree unless
the table says something different. The defaults file had these baseline
lines: `RC5_OPTION`, `RC6_OPTION`, `RC7_OPTION` (then 0), `RC8_OPTION`,
`DISARM_DELAY`, `ARMING_RUDDER`, `FLTMODE_CH`, `FLTMODE1` to `FLTMODE6`,
`GUID_TIMEOUT`, `GUID_OPTIONS`, `ARMING_SKIPCHK`, `FS_THR_ENABLE`,
`FS_THR_VALUE`, `RC_FS_TIMEOUT`. The radio was `RC_CHANNELS_OVERRIDE` from
system 255 on SERIAL0, as in B-F46. Times are FC time, from `RC_CHANNELS`
(the FC reads the channel) to `SERVO_OUTPUT_RAW` (motor outputs), both at
50 Hz. The time between the transmitter and the FC is not in these numbers.
`test_f_emergency_stop.py` keeps one flight as a SITL test, with the arm
that fc_link itself writes. It passed 2 times on 2026-11-28, and it failed
1 time on purpose, with `RC5_OPTION` 0 in the file. With `RC7_OPTION` 18 in
the file it passed again on 2026-11-29 (71 s). Since the review of PR #17
this test plays the radio on the RC input port, with the companion-loss
lines (see above).

| Case | Result |
| --- | --- |
| Switch low, ALT_HOLD and GUIDED: MAVLink arm | Refused: `COMMAND_ACK` result 4 (failed), `Arm: Motors Emergency Stopped` |
| Switch low, ALT_HOLD: yaw stick held right for 4 s | Refused, the same message |
| Switch low, GUIDED: forced MAVLink arm | Accepted. Motor outputs stay at 1000 us. `Disarming motors` 5.0 s later |
| Low to high in GUIDED | `Arm: Guided mode not armable`, not armed. A MAVLink arm then passes (result 0) |
| Low to high in RTL, then the mode switch to ALT_HOLD | `Arm: RTL mode not armable`, not armed in RTL, and not armed after the mode change. In GUIDED a MAVLink arm then passes |
| Low to high in ALT_HOLD | `Arming motors` 0.2 s after the FC reads the channel. Motor outputs at idle (1100 us) 2.0 s later |
| High at FC start | `PreArm: Motors Emergency Stopped`, repeated each 30 s. MAVLink arm refused in ALT_HOLD and in GUIDED. After low, then high in GUIDED: a MAVLink arm passes |
| Armed on the ground, throttle low, switch high | `Disarming motors` 9.9 s after arming, in ALT_HOLD and in GUIDED, and after a change from ALT_HOLD to GUIDED while armed |
| GUIDED hover at 10 m for 30 s, throttle stick low | Stays armed, no message |
| ALT_HOLD hover at 10 m for 30 s | Stays armed, no message |
| Switch low in the GUIDED hover at 10 m | Motor outputs at 1000 us 0.22 to 0.26 s after the FC reads the channel. Still armed, still GUIDED. On the ground 1.8 s after the switch, at 11.8 m/s. `Disarming motors` 5.0 s after the stop |
| Switch low in the ALT_HOLD hover at 10 m | The same: 0.22 to 0.26 s, `Disarming motors` 5.0 s after the stop |
| Switch low for 1.0 s in a GUIDED hover at 40 m, then high | Motor outputs back 0.24 s after the FC reads the channel high. The vehicle fell to 18.9 m (21 m lost, 12 m/s down), then climbed back to 40 m in GUIDED. Still armed |
| Switch low in a GUIDED hover at 160 m, high again after the disarm | `Disarming motors` 5.0 s after the stop, at 95 m in the fall. Switch high: `Arm: Guided mode not armable`, not armed. A MAVLink arm from the ground station then passed in the fall (`Arming motors`), but the motor outputs came only to idle 2.0 s later and the vehicle hit the ground at 16.7 m/s |
| The same in ALT_HOLD, throttle stick at centre | `Disarming motors` 5.0 s after the stop. Switch high: `Arm: Throttle (RC3) is not neutral`, not armed. The vehicle hit the ground. Not tested: the throttle stick low |
| Armed on the ground for 6 s, then switch low | Motor outputs stop and `Disarming motors` at the same time, 0.2 to 0.3 s after the FC reads the channel |
| Armed on the ground for 3 s, then switch low | Motor outputs stop after 0.22 to 0.26 s. `Disarming motors` 5 s after arming |
| Armed on the ground in GUIDED: switch low for 1 s, then high | Motor outputs stop, then come back to idle. Still armed |
| Switch high, ALT_HOLD: yaw stick left, then right | Disarms, then arms: the yaw stick still works |
| A MAVLink arm when the FC is armed | Accepted (result 0), no message |
| GUIDED hover at 20 m: throttle channel at 900 us (radio failsafe), then switch low | `Radio Failsafe`, RTL. The switch does nothing for the 4 s of the failsafe: the motors run. When the throttle channel goes back to 1000 us with the switch still low: `Radio Failsafe Cleared`, and the motor outputs stop 0.3 s later |

With the companion-loss lines of section 11 also in the defaults file
(`FS_GCS_ENABLE` 1, `MAV_GCS_SYSID` 1, `FS_OPTIONS` 16), a heartbeat
stand-in on SERIAL1 as system 1, and the radio on SITL's own RC input port
(not MAVLink):

| Case | Result |
| --- | --- |
| GUIDED hover at 20 m, the companion heartbeat runs, switch low | Motor outputs stop 0.28 to 0.32 s after the FC reads the channel. `Disarming motors` 5.0 s after the stop. No failsafe message |
| GUIDED hover at 20 m, the heartbeat stops, then switch low in RTL | `GCS Failsafe` and RTL 3.0 s after the last heartbeat. Then the switch: motor outputs stop after 0.20 to 0.24 s, in RTL |
| Disarmed, `GCS Failsafe` on, low to high in ALT_HOLD | Not armed: `Arm: GCS failsafe on`. After the heartbeat is back (`GCS Failsafe Cleared`), low to high arms |
| Armed on the ground from the switch, the heartbeat stops | `GCS Failsafe - Disarming` 3.0 s later |
| An `RC_CHANNELS_OVERRIDE` of channel 5 to 2000 us from system 255, radio switch low | Ignored. Channel 5 stays at 1000 us |
| The same override from system 1 (the Cubie's system ID) | Accepted. Channel 5 reads 2000 us and the FC arms in ALT_HOLD. 3 s after the last override the channel is back at 1000 us (point 2 of 12.9) |
| The same override from system 1, with `RC_OPTIONS` 8738 in the defaults file (bit 1 added: ignore MAVLink overrides) | Ignored. Channel 5 stays at 1000 us and the FC does not arm. The radio switch still arms. The overrides still count as a sign of life from system 1 |
| The heartbeat stops, but overrides from system 1 continue (8 s) | No failsafe. `GCS Failsafe` comes 2.9 s after the last override |
| The radio played by overrides from system 1: GUIDED hover, the heartbeat stops for 10 s | No failsafe and no RTL: the overrides hold it off. The stop then acts as before (0.20 to 0.24 s) |

So a SITL test that has the companion-loss lines must not play the radio
with `RC_CHANNELS_OVERRIDE`. From system 255 the FC ignores it. From
system 1 the FC takes it for the companion: the failsafe can then not
start. Since B-D14 the baseline has `RC_OPTIONS` 8738, and the FC uses no
override from any system; an override from system 1 still holds the
failsafe off. SITL's RC input port (UDP 5501 + 10 times the instance number, 16
values of 2 bytes) is a receiver input and has neither problem.

One closed-loop harness flight with the three lines (S1, probe seed
3803085710, speedup 2, 1 job): pass, landed, the recording replays. The
committed harness cannot fly it, because its pilot uses channel 5 as the
mode switch. A scratch script put the mode switch on channel 6 and the arm
switch on channel 5 for that run, with the order of section 12.3. The same
script gave the two "do not use" results of section 12.3, and the result
for "arm switch low, then the mode switch into GUIDED" as it was before
B-D11 (1 run each). Contract finding B-F58 has the detail and says what the
harness needs.

### 12.7 Bench check (propellers off)

Do this after step 6 of section 7, and again with motor power after step 9
if the owner chooses to power the motors. Mission Planner is on USB, and
its Messages tab is open. The transmitter's own checks, and the steps with
the transmitter and the FC together, are in `v2/deploy/radio/README.md`
section 8 (B-D13). The steps below are the FC's pass lines.

1. Read the lines back: `RC5_OPTION` 165, `RC7_OPTION` 18, `DISARM_DELAY`
   10, `FS_OPTIONS` 24, `PILOT_THR_BHV` 0, `RC_OPTIONS` 8738,
   `FENCE_OPTIONS` 0, `FLTMODE_GCSBLOCK` 16. Then look at each `RCn_OPTION` from 1 to 16: each is
   0 but channel 5 (165) and channel 7 (18). The lint sees only the lines
   of the file, so an old option on channels 1 to 4 or 9 to 16 of a used FC
   shows only here.
2. Radio Calibration screen: channel 5 shows about 1000 us at "disarmed"
   and about 2000 us at "armed". Channel 7 shows about 1000 us. No stick,
   trim or other switch moves channel 5 or channel 7.
3. Stage 1. Press the stop button one time, for as short a time as you can.
   Channel 7 must go to about 2000 us and stay there. The FC must show
   LAND. This needs no GPS position.
4. In LAND, try to arm with the arm switch and from Mission Planner: the FC
   must refuse with `Arm: Land mode not armable`.
5. Move the mode switch while channel 7 is high. The FC shows the mode of
   the new position (with a GPS position for GUIDED and RTL). The pilot
   must know this: the mode switch ends stage 1.
6. Reset the stop state (B-D13). Channel 7 must go back to about 1000 us,
   and the FC must show the mode of the mode switch. The FC must stay
   disarmed.
7. Stage 2. Arm switch low. Try to arm from Mission Planner: the FC must
   refuse with `Arm: Motors Emergency Stopped`. Try the yaw stick: the same.
8. ALT_HOLD, arm switch high: `Arming motors`. Leave it: `Disarming motors`
   after 10 s. Set the switch low.
9. Arm switch high again. With motor power, increase the throttle a little
   so that the motors turn. Arm switch low: the motors must stop at once,
   and `Disarming motors` must come 5 s or less after it. Measure both
   times. Record how the AM32 ESC stops the motors (brake or free run).
10. Stage 2 from the button. Arm again, with motor power and the motors
    turning. Press 1: the FC must show LAND. On the bench the FC can take
    the vehicle for landed and disarm; record what it does. Then press 2 as
    B-D13 says (a new press after a real release, held with no break;
    B-F87): channel 5 must go to about
    1000 us and stay there, and motors that still turn must stop. Record
    the time from the start of the hold to channel 5 low.
11. Arm again, arm switch low, then high again after 1 s: the motors start
    again. The pilot must know this.
12. Link loss. Arm again. Set the transmitter to off with the arm switch
    high. The FC must show `Radio Failsafe`. Look at channel 5 and channel
    7 during the loss: they must not change, and the motors must not stop.
    If channel 5 goes low on a link loss, the vehicle would fall instead of
    RTL. If channel 7 goes high on a link loss, each link loss would be a
    landing. Find the receiver setting that makes it send nothing on a link
    loss, and do this step again. Set the transmitter to on with the arm
    switch high: the FC must not disarm, and the motors must not stop. The
    Pocket shows the throttle warning, the switch warning and the
    checklist first. RTN leaves each one. Do not move a switch
    (`v2/deploy/radio/README.md`, section 6; B-F88).
13. Link loss in stage 1. Press 1, wait 10 s, set the transmitter to off
    and on. When the link is back, channel 7 must still be high and the FC
    must still show LAND. Then do it again with a power loss of the
    transmitter 2 s after press 1: take a battery cell out. B-D13 says the
    latch can be lost then, and a normal switch-off saves it
    (`v2/deploy/radio/README.md`, section 3.5, and its bench step B14).
    Record what channel 7 and the FC mode do. This is the case of 12.5,
    row 23.
14. Power the FC with the arm switch high: `PreArm: Motors Emergency
    Stopped` must show. Set the switch low: the message must go away.
15. Power the FC with channel 7 high (stage 1 active on the transmitter):
    the FC must show LAND. Reset the stop state: the FC must show the mode
    of the mode switch.
16. With a GPS position: mode switch to GUIDED, then arm switch high. The
    FC must show `Arm: Guided mode not armable` and must not arm. The same
    in RTL (`Arm: RTL mode not armable`).
17. Stop the Cubie's companion program while the FC is in LAND and armed
    (motor power, propellers off): the FC must show `GCS Failsafe -
    Continuing Landing` or disarm as "landed". It must not show RTL.
18. Look at what the ExpressLRS transmitter module does when channel 5 is
    high (it takes channel 5 as its own "armed" state). Record anything
    that changes the link. Contract finding B-F77 lists what the ExpressLRS
    documents say about it.
19. With a GPS position and the mode switch at ALT_HOLD, select GUIDED in
    Mission Planner. The FC must refuse with `Mode change to Guided failed:
    GCS entry disabled (FLTMODE_GCSBLOCK)` (B-D15). Then the mode switch to
    GUIDED: the FC must show GUIDED. RTL from Mission Planner must pass.

SITL cannot show these, so the bench is the first evidence: the real
channel values of the transmitter, the time from the button and the switch
to the FC, the receiver's output on a link loss, what the transmitter sends
after its own restart, the ESC and the motors.

### 12.8 The candidates for "the same control a second time"

| | A: two channels, the FC only | B: one channel with two functions in the FC | C: one button, the transmitter makes the two channels |
| --- | --- | --- | --- |
| The pilot's controls | A LAND switch and the arm switch | One 3-position switch | One momentary button, pressed two times; the arm switch stays a direct stage 2 |
| FC side | `RC7_OPTION` 18 and `RC5_OPTION` 165. Parameters only. Built here | Not possible with parameters in 4.7.0. Only with a Lua script on the FC | The same as A |
| Transmitter side | Two plain switches | One plain switch | Press logic in the transmitter (EdgeTX logical switches). Decision B-D13 |
| Tested | SITL, this section | Not built, not tested | The FC side: SITL, with the channel series of B-D13's reference model. The transmitter: not loaded on a radio (B-F80) |
| State | The FC side of the choice | Rejected for now | Chosen by Samuel on 2026-11-29 |

Why B needs a script. An RC channel has one option (`RCn_OPTION` is one
number). Option 18 selects LAND only at "high": at "middle" it does nothing,
and a move from high to middle ends the landing (SITL, 2 runs). Option 165
reads its three positions as stop / stop released / arm (4.7.0 source;
SITL, 2 runs for the middle). No option value gives "LAND at the middle and
motor stop at high".

What a Lua script would cost (4.7.0 source and metadata; nothing was built
or run):

- `SCR_ENABLE` 1, and an FC restart to start it.
- A script file on the FC's SD card (`APM/scripts`). The parameter file
  cannot carry it. It is a second thing to install, to version and to check
  on the bench, and `check_params.py` cannot see it.
- Memory: the source gives a script heap of 200 kB (`SCR_HEAP_SIZE`) on
  boards of the 1 MB memory class. The H743 has 1 MB of RAM. The class of
  the MatekH743 build was not checked.
- If the script stops (a Lua error, no memory, a missing or bad SD card),
  the stop that lives in the script is gone. The FC says so in a message
  and refuses to arm (`AP_Scripting::arming_checks`). In flight nothing
  takes the script's place.
- The safety function would then be in code that this project must write
  and test, where candidate A uses two functions of the firmware.

So B adds a failure point that A does not have, and it gives nothing that C
does not give. It is not built. Whether an FC-side option stays in the repo
is an open point with Samuel (B-D13). `v2/deploy/radio/README.md` names the
place for such a variant: its own folder beside `pocket/`. No such folder
exists.

C as a proposal was: the first press latches channel 7 high, the second
press puts channel 5 low. B-D13 built it for the Pocket, with a lockout, a
release time and a hold time for the second press (B-F87). Its failure modes as the FC sees them are
rows 20 to 26 and 40 to 46 of the failure matrix (12.5). Most of them are
cases of one fact: the FC cannot hold stage 1 by itself, so the transmitter
must hold channel 7 high until the vehicle is on the ground.

### 12.9 Open points for the owner

1. **The yes to this build.** The two stages are Samuel's decision (B-D12),
   and so is "one button pressed twice" on the Pocket (B-D13). The channels
   and each value are Provisional proposals. He has not said yes to them.
   The transmitter side has its own list: `v2/deploy/radio/README.md`,
   section 11 ("radio README" below). Its points 1 to 4 are the controls,
   the press timing, the EdgeTX version and the ExpressLRS settings.
2. **`RC_OPTIONS` bit 1 ("Ignore MAVLink Overrides").** Closed by decision
   B-D14 (Samuel, 2026-11-29): the baseline holds 8738, and lint rule R23
   holds 8738 exactly. Without the bit, an `RC_CHANNELS_OVERRIDE` from
   system 1 blocked both stages (row 29). With it, both stages acted while
   overrides from system 1 and system 255 ran (row 29; contract B-F90). Cost
   that he accepted: no stick or switch input through a ground station.
   `RC_OVERRIDE_TIME` has no rule: with bit 1 the FC uses no override value,
   whatever the timeout (B-F90). What bit 1 does not close (4.7.0 source,
   not run): an override from system 1 still counts as a sign of life for
   the companion-loss failsafe (12.6), and it still counts as a new radio
   frame, so a stream of overrides could hold off the radio failsafe of a
   receiver that sends no frames (B-F90).
3. **`FS_OPTIONS` bit 3.** It is in the baseline now (24). Without it a
   stage 1 landing became RTL when the Cubie stopped, when the radio link
   was lost and when the low-battery failsafe started (rows 11, 13, 14).
   B-F38 had left it out because of its side effects. They are: (a) each
   of the three failsafes keeps a landing that runs, in LAND and in the
   landing part of RTL, where it would give RTL before; (b) in the landing
   part of RTL the FC changes to LAND and waits 4 s before it goes on down
   (SITL, 2 runs each for companion loss and radio loss); (c) a vehicle
   that lands far from home in a link loss stays there. The EKF failsafe
   and the fence do not use this bit. Recommendation: keep 24.
4. **Stage 1 does not hold itself.** A channel 7 that goes low, the mode
   switch, a MAVLink mode command (to RTL or a mode other than GUIDED since
   B-D15) and the fence each end the landing (rows 17, 20 to 28), and no FC
   parameter can make LAND stay. What can be done:
   - The transmitter holds channel 7 high (B-D13). Its gap was a restart
     less than 5 s after press 1 (B-F81). Closed for a restart with the arm
     switch high by decision B-D16 (Samuel, 2026-11-29): the transmitter
     comes back in stage 1, and in SITL the landing continued through the
     gap and LAND held after it (rows 23 and 76; contract B-F97). Its cost:
     each restart in flight is a landing (row 25).
   - The pilot does not move the mode switch in stage 1 (12.3; radio
     README, section 11, point 5).
   - `FLTMODE_GCSBLOCK`: closed for GUIDED by decision B-D15 (Samuel,
     2026-11-29). The baseline holds 16, and lint rule R26 holds it. A
     GUIDED command over MAVLink is refused from both IDs, also in a
     landing, and the mode switch still selects GUIDED (row 27; contract
     B-F91). Still open: a MAVLink command to RTL or to one of 13 other
     modes still ends a landing (rows 27 and 28). The other bits of the
     parameter can block the 13 modes, but not RTL or LAND. The mission
     needs none of the 13 over MAVLink. A ground station would lose them.
     Contract B-F91 has the list; only GUIDED is decided.
   - A LAND slot on the mode channel (`FLTMODE5` 9, 1621 to 1749 us) that
     the transmitter selects together with channel 7. In SITL the FC then
     stayed in LAND when channel 7 alone went low, and there was no race
     between the two channels: both ask for the same mode (2 runs with
     both channels changed in one frame; 2 runs each with the two changes
     14, 60 and 160 ms apart, in both orders: row 67). It does not help in
     a transmitter restart, where both channels come back together, and the
     pilot loses
     the mode switch while stage 1 is on. B-D13 rejected a stop logic that
     moves channel 6, for two reasons (B-F78; radio README, section 3.6).
     The first reason is a race between channel 6 and channel 7. It is a
     reading of the 4.7.0 source and was not run. B-F78 does not name the
     mode that channel 6 would select. The SITL result here differs from it
     for a LAND slot, also with the two channels at different times, as
     ExpressLRS sends them in different packets (row 67). Not shown: a real
     ExpressLRS link. The second reason is the restart, and it stands. The
     slot is not built, and the choice of B-D13 does not change.
5. **After a stage 1 that did not hold, the button cannot ask again.** With
   the one-button logic the next held press after a real release is stage 2
   while the transmitter still holds stage 1. After a transmitter restart
   the button starts again: the first press is the tap and never stage 2
   (B-D16, B-F93). The FC needs channel 7 low for 0.2 s and then high
   to take a second LAND. A low pulse of 0.3 s did that in SITL, and in a
   landing that still ran it cost 0.1 s in GUIDED and no height (2 runs
   each). So a short press in stage 1 could mean "land again". Decision
   B-D17 (Samuel, 2026-11-29) defers "land again" from the button: the
   rules stay simple and the same everywhere. The pilot's way out stays the
   mode switch (12.3). As built, a short press in stage 1 does nothing.
6. **A transmitter that comes on with the arm switch high arms the
   vehicle** on the ground in ALT_HOLD (row 43). Since B-D16 the transmitter
   also sends channel 7 high in that frame. The FC still arms (`Arming
   motors`), takes LAND in the same heartbeat, and disarms 2.0 s after the
   arm. The motor outputs stayed at the stop value: LAND disarms a landed
   vehicle at the end of the 2 s arming delay, before the idle (SITL, 2
   runs; source). So the propellers did not turn, but the FC armed, and
   that rests on the timing of the arming delay and the land detector. The
   FC has no parameter against it: for option 165 it skips only the first
   read after its own start. The transmitter's switch warning is the protection (B-D13). The
   pilot can skip that warning with a key, and EdgeTX shows no warning
   after a watchdog restart (radio README, sections 3.5 and 9.2). B-D13
   rejected "channel 5 low at power-on", because a restart in flight would
   then be a fall (radio README, section 3.6; point 6 of its section 11).
7. **The FC does not refuse a launch with channel 7 high** (rows 40, 52).
   The check before each flight (12.4) and the transmitter's own warning
   are the protection. The Pocket says "landing" each 10 s while stage 1
   is latched (radio README, section 3.8).
8. **Neither stage acts in a radio link loss** (row 34). The FC flies RTL,
   or a landing continues. Nothing gives a motor stop then. Rule B-D6 keeps
   the Cubie and Wi-Fi out of this function, so this stays open by design.
9. **The landing is slow.** 0.5 m/s from 10 m: 20 s (SITL). Faster values
   exist (`LAND_ALT_LOW_M`, `LAND_SPD_MS`). They are flight-test choices.
10. **The launch order for an autonomous flight** (12.3). Decision B-D11
    is in `main`: the arm switch can be the last step, inside 15 s. That
    order did not fly with the whole baseline of this section.
11. **Channel 7 is free of the old stop.** B-F46 named `RC7_OPTION` 81
    (Disarm) as a second choice for channel 7. Channel 7 is now the LAND
    switch.
12. **The yaw stick.** `ARMING_RUDDER` 2 stays. The yaw stick arms and
    disarms while channel 5 is high. With `ARMING_RUDDER` 0 the arm switch
    is the only way to arm from the transmitter.
13. **A stage 2 in flight ends in a fall.** After 5 s the FC is disarmed
    and nothing arms it again in the fall. Before 5 s the motors start
    again, but a stop of 1 s cost 21 m in SITL, and a stop of 0.3 s cost
    7 m. The search altitude is 10 m.
14. **A lost stage 2 latch can start the motors of a vehicle that fell**
    (rows 64 to 66 and 71 to 75, B-F84, B-F97). For 5 s after a motor stop
    the FC is armed, and a channel 5 that comes back high starts the
    motors, also as the first frame after a radio failsafe. Before B-D16
    the FC was then in RTL from the failsafe, so it tried to fly (row 64).
    Since B-D16 the Pocket brings channel 7 back high too, and the FC stays
    in LAND: the vehicle did not fly, but on the ground its motors ran for
    3.0 to 3.9 s, up to 1522 us, before LAND disarmed (row 72). With the
    link back in the fall they started, did not stop the fall, and ran 4.1 s
    (row 74). With the link back 4 s after the stop the FC disarmed at the
    return (row 73). After the 5 s the FC is disarmed and nothing
    starts. The 5 s are half of `DISARM_DELAY`: the same time that lets the
    pilot take back a stop by mistake (12.3). With the Pocket this needs a
    stage 2 from the button, a transmitter restart that loses the latch
    (B-F81), and the link back inside the same 5 s. Ways to close it, none
    built: a shorter `DISARM_DELAY` (it also shortens the time on the
    ground before the FC disarms, and the time to take a stop back); a
    transmitter that saves the stage 2 latch at once; or the rule "after
    stage 2 from the button, also set the arm switch to disarmed", which
    makes channel 5 low on the switch itself. The rule costs nothing and is
    the recommendation. It is in the rule table of decision B-D17 now (12.3:
    "Stage 2 from the button: also set the arm switch to disarmed"), and in
    SITL it kept the motors stopped (row 75). It is a rule for the pilot,
    so the case stays open until the bench shows the restart time of a real
    transmitter.
