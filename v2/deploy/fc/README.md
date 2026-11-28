# SkyWeave FC parameter baseline (contract B-D4)

This folder holds the ArduCopter parameter baseline for the SkyWeave cone X
quad. The operator loads it with a ground station. The companion software
never writes a parameter (contract [F1]).

**Every value here is Provisional. No value is Measured.** The file was
built on 2026-11-27 from the ArduPilot documentation, the contract and the
V-F6 airframe numbers. It was not loaded on the real flight controller (FC).

| File | Content |
| --- | --- |
| `skyweave_cone_x.param` | 131 parameters, `NAME,VALUE`, in 15 groups |
| `README.md` | This file: the reason and the source of each value |
| `check_params.py` | The checks: project rules, ArduPilot metadata, SITL read-back |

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
   | 5 | Arm switch and emergency stop (B-D10). It is also the ExpressLRS arm channel | 2-position switch, not a momentary switch |
   | 6 | Flight mode: ALT_HOLD / GUIDED / RTL | 3-position switch |
   | 7 | No function | Nothing. Remove the old emergency stop switch from the model |
   | 8 | Approve, read by the companion ([F7]) | 2-position or momentary switch |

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
11. **Arm switch (`RC5_OPTION` 165).** The arm switch is the emergency
    stop (section 12). Make sure that channel 5 is below 1200 us with the
    switch at "disarmed" and above 1800 us at "armed". Make sure that no
    other switch or mix of the transmitter moves channel 5. Make sure that
    channel 7 does not move (`RC7_OPTION` 0).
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
| `RC_OPTIONS` | 8736 | Bit 5 (32): throttle must be at zero to arm (default). Bit 9 (512): no CRSF mode/rate message for ExpressLRS. Bit 13 (8192): 420 kbaud for ExpressLRS | CRSF; PARAM |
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
| `RC5_OPTION` | 165 | Arm / Emergency Motor Stop on the arm switch. High arms in a pilot mode. Low stops the motors in any mode. Channel 5 is the ExpressLRS arm channel. CHECK 11. Section 12 | Contract B-D10, B-F46; AUX; ELRS |
| `RC6_OPTION` | 0 | The mode channel must have no other function. Default | AUX |
| `RC7_OPTION` | 0 | No function. Before B-D10 it was 31 (Motor Emergency Stop). Options 31 and 165 share one stop flag in the FC, so 31 must not stay on any channel. The file holds 0 so that an old 31 on the FC cannot stay | Contract B-D10, B-F46; AUX |
| `RC8_OPTION` | 0 | Approve channel: a plain channel. The companion reads it from `RC_CHANNELS`. Default | Contract [F7], §9 |
| `ARMING_RUDDER` | 2 | The yaw stick still arms and disarms. Default. With the arm switch low the FC refuses a yaw-stick arm (section 12) | PARAM |
| `DISARM_DELAY` | 10 | Seconds on the ground with low throttle before the FC disarms by itself. Default. When the emergency stop is active, the delay is half of this value: 5 s. Range 0 to 127. With 0 the FC never disarms by itself | Contract B-D10, B-F46; PARAM |

Notes:

- STABILIZE is the fallback for the low position (E1-D16). To use it, set
  `FLTMODE1`, `FLTMODE2` and `FLTMODE3` to 0.
- The FC refuses GUIDED and RTL when it has no position. On the bench
  without a GPS fix, the mode stays the same when you move the switch to
  centre or high.
- `GUID_OPTIONS` 0 means that the transmitter cannot arm in GUIDED. Only
  the companion can (contract [M12]), and its setpoint gate is locked on the
  real FC (B-D1).
- Emergency stop: the arm switch (channel 5) low stops the motors in any
  mode. Section 12 has the behaviour, the pilot's procedure and the bench
  check. Lint rules R07 and R08 hold these lines.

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
| `FS_OPTIONS` | 16 | Bit 4 only: the companion-loss failsafe changes nothing in a pilot mode (ALT_HOLD). The firmware default (SITL shows 16). Bits 0 to 2 stay off: no failsafe continues in AUTO or GUIDED | Contract B-D5, B-F34, T20; PARAM |
| `FS_EKF_ACTION` | 1 | Bad position estimate: land, in modes that need position. Default | FS-EKF |
| `FS_EKF_THRESH` | 0.8 | Default | FS-EKF |
| `FS_CRASH_CHECK` | 1 | Disarm after a crash. Default. A tether string can stop a propeller (V-D14) | CRASH; Contract V-D14 |

An FC failsafe changes the mode. The mission sees a mode that is not GUIDED
and goes to `ABORT` (T20). The companion does not change the mode back
([M10]).

With `MAV_GCS_SYSID` 1 the FC accepts `RC_CHANNELS_OVERRIDE` and
`MANUAL_CONTROL` only from system 1. A ground station (system 255) cannot
override RC channels. The companion never sends an override ([F7]). Do not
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
| Arm switch | None. The harness pilot uses channel 5 as the mode switch | `RC5_OPTION` 165 on channel 5 | The emergency stop (B-D10). The FC refuses the mission's arm while the stop is active. The committed harness cannot fly with this line (section 12.4) |
| `RC7_OPTION` | 7 (`copter.parm`) | 0 | No function on channel 7 (B-D10) |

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

The file holds 131 of about 1300 parameters. A parameter that is not in the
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
   - Channel 7 does not move.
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
   (check 10). Then do the arm switch check of section 12.5.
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
   that starts again in less than 3 s, a companion that stopped before the
   pilot selected GUIDED, and a vehicle in LAND.
5. **`GUID_TIMEOUT`.** 3 s is the tested value. At 2.5 m/s the vehicle
   moves 7.5 m in that time (E1-F21). A shorter value is possible after a
   SITL run.
6. **No FC speed limit on velocity setpoints.** Section 3.14. The FC flies
   the velocity that the companion sends. Only [F6] limits it.
7. **Emergency stop on the arm switch.** Contract B-D10, Provisional: the
   owner's explicit yes is still open. Section 12 has the behaviour, the
   pilot's procedure, the SITL results and the open points (12.6).

## 10. Validation

`check_params.py` has three checks. None of them talks to an FC.

| Check | What it proves | Needs |
| --- | --- | --- |
| `lint` | The file parses, has no duplicate, holds the 20 project rules R01 to R20 (each names its contract clause), and has no calibration, tuning or simulator name | Python 3.10, nothing else |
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
  `RC_CHANNELS_OVERRIDE` from that system ID counts too.
- The failsafe is not active until the FC gets a first heartbeat from that
  system ID after power-on.
- The failsafe starts when the time since the last heartbeat is more than
  `FS_GCS_TIMEOUT`. In SITL the FC acted 3.0 to 3.3 s after the last one.
- The action depends on the state. `FS_OPTIONS` bit 4 keeps a pilot mode
  out of it.

| State when the heartbeat stops | What the FC does | Message |
| --- | --- | --- |
| Disarmed | No action. It then refuses to arm until the heartbeat comes back | `GCS Failsafe`, then `PreArm: GCS failsafe on` |
| Armed on the ground | Disarms | `GCS Failsafe - Disarming` |
| GUIDED in flight | RTL. With no position: Land (source; not tested) | `GCS Failsafe` |
| ALT_HOLD in flight (the pilot flies) | No mode change. The pilot keeps control | `GCS Failsafe - Continuing Pilot Control` |
| LAND in flight | RTL: the vehicle stops the landing (point 3 of 11.5) | `GCS Failsafe` |
| RTL | Stays in RTL | `GCS Failsafe` |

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
| LAND at 9 m (asked by the ground station), the stand-in stops | 2 | RTL after 3.1 s in both runs |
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
   `MAV_GCS_SYSID` 1, `MAV_GCS_SYSID_HI` 0, `FS_OPTIONS` 16.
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
7. Stop the companion with `kill -9` and let systemd start it again. Record
   the time between the last log line of the old process and the first of
   the new one. Compare it with point 1 of 11.5.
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
   pilot's switch is the exit. The service file has `RestartSec=1`. In the
   SITL container the gap was 2.0 s. The gap on the Cubie is not known.
   A fix on the Cubie side: a restart delay above `FS_GCS_TIMEOUT`.
2. **A companion that stopped before the pilot selected GUIDED.** The
   failsafe acts one time, when it starts. In ALT_HOLD it does nothing.
   When the pilot then selects GUIDED, the vehicle holds its position and
   the FC does not go to RTL. The mission cannot launch with no companion,
   so this needs a switch move into GUIDED with a dead companion.
3. **LAND.** If the vehicle is in LAND and the companion stops, the FC goes
   to RTL. `FS_OPTIONS` bit 3 (value 8, "continue if landing") stops that,
   but it also changes the radio and battery failsafes. It is not set.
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
   never gets a first one. Also, with `MAV_GCS_SYSID` 1 the FC ignores the
   harness's RC override of the mode switch. A gate run with the baseline
   as a defaults file (section 5) needs both points solved first.

## 12. Emergency stop on the arm switch (contract B-D10)

Decision B-D10 (2026-11-28, Provisional): the pilot's arm switch on RC
channel 5 arms the vehicle, and it is the emergency stop. Decision B-D6
gives the rule behind it: the radio and the FC own the safety functions, and
no safety function depends on the Cubie or on Wi-Fi. The owner was told of
this setup on 2026-11-28 and did not object. His explicit yes is still open.

The three lines are in section 3.3: `RC5_OPTION` 165, `RC7_OPTION` 0,
`DISARM_DELAY` 10. The motor emergency stop on channel 7 (`RC7_OPTION` 31,
brief 3.11) is gone. All of this section is from the pinned SITL. Nothing
here is Measured on the vehicle.

### 12.1 What the FC does

"Low" is the switch at "disarmed" (about 1000 us). "High" is the switch at
"armed" (about 2000 us).

| Switch and state | What the FC does | Message |
| --- | --- | --- |
| Low, disarmed | It refuses each arm: a MAVLink arm (from the Cubie or a ground station) and the yaw stick | `Arm: Motors Emergency Stopped` |
| Low to high in ALT_HOLD, disarmed | It arms 0.2 s later. The motors turn at idle 2 s after that | `Arming motors` |
| Low to high in GUIDED or RTL, disarmed | It does not arm. The stop is released: a MAVLink arm then passes | `Arm: Guided mode not armable`, `Arm: RTL mode not armable` |
| High when the FC gets power | It does not arm, and the stop is active. No arm passes until the switch goes low one time | `PreArm: Motors Emergency Stopped` |
| High to low, armed, in any mode, on the ground or in flight | The motor outputs go to the stop value 0.2 to 0.3 s after the FC reads the channel. The FC stays armed. The mode does not change | None |
| The switch stays low | The FC disarms 5.0 s after the stop (half of `DISARM_DELAY`). On the ground the time since arming counts: after more than 5 s armed on the ground, it disarms at once | `Disarming motors` |
| Back to high before the FC has disarmed | The motor outputs come back 0.24 s later, in flight too | None |
| Back to high after the FC has disarmed in flight | The switch does not arm, in GUIDED and in ALT_HOLD with the throttle stick at centre. The vehicle falls to the ground (section 12.4) | `Arm: Guided mode not armable`, `Arm: Throttle (RC3) is not neutral` |
| High, armed on the ground, throttle low | The FC disarms 10 s after arming (`DISARM_DELAY`), in ALT_HOLD and in GUIDED | `Disarming motors` |
| High, in flight | No automatic disarm (30 s hover in GUIDED and in ALT_HOLD) | None |
| Radio failsafe is active (section 3.6) | The FC does not read the switch. When the radio link comes back, the switch position at that moment acts | `Radio Failsafe` |

A forced MAVLink arm (the Mission Planner "force arm") passes with the
switch low. The motor outputs stay at the stop value, and the FC disarms by
itself after 5 s. The Cubie never sends a forced arm.

The yaw stick (`ARMING_RUDDER` 2) still arms and disarms while the switch is
high.

### 12.2 The pilot's procedure

The arm switch is a 2-position switch. It is not a momentary switch. Put it
where a finger cannot move it by accident: switch low in flight stops the
motors, and the vehicle falls.

**Before power.** Transmitter on. Arm switch low. Mode switch at ALT_HOLD.
Throttle low. Then connect the battery. If the FC gets power while the
switch is high, it shows `PreArm: Motors Emergency Stopped`: set the switch
low, then continue.

**Manual flight (ALT_HOLD).**

1. Arm switch high. The FC arms. The motors turn at idle after 2 s.
2. Fly. If the vehicle stays on the ground with low throttle for 10 s, the
   FC disarms: set the switch low, then high.
3. After the landing: arm switch low.

**Autonomous flight (GUIDED).** The mission arms the vehicle by itself when
the pilot moves the mode switch into GUIDED (T03, [M12]). The FC accepts
that arm only when the stop is released. The transmitter cannot arm in
GUIDED. The order below is the one that flew in the SITL closed loop
(section 12.4). It needs a GPS position: without one the FC refuses RTL and
GUIDED, the mode stays ALT_HOLD, and the arm switch arms the vehicle.

1. Mode switch to RTL (high). Make sure that the FC shows RTL.
2. Arm switch high. The FC shows `Arm: RTL mode not armable`. That is
   correct: the FC is not armed, and the stop is released.
3. Mode switch to ALT_HOLD (low). The FC stays disarmed.
4. Prime the trial on the page.
5. Mode switch to GUIDED (centre). The mission arms and takes off.

Do not use these orders:

| Order | What happens |
| --- | --- |
| Arm switch low, then the mode switch into GUIDED | The mission goes to `LAUNCH` and asks for the arm one time. The FC refuses it. The mission does not ask again and stays in `LAUNCH` (E1-F11). Switch high after that does not arm the FC. How the pilot best leaves this state was not tested |
| Arm switch high in ALT_HOLD, then prime | The FC is armed, so the page refuses the prime (`rejected_state`, T01) |
| Prime, then arm switch high in ALT_HOLD, then the mode switch into GUIDED | The FC is armed on the ground. The mission waits (T03 needs a disarmed vehicle). After 10 s the FC disarms. Then the mission arms and takes off by itself, with no new action from the pilot |

**Emergency.** Arm switch low, in any mode. The FC stops the motors 0.2 to
0.3 s after it reads the switch (SITL), and the vehicle falls. Leave the
switch low. If the stop was a mistake, switch high again before 5 s have
passed: the motors start again. In the SITL run a stop of 1 s at 40 m cost
21 m of height.

**Lost radio link.** The FC flies RTL by itself. Do not move the arm switch
during the link loss, unless the vehicle must fall when the link comes back:
the FC acts on the switch position at the moment the link returns.

The mode switch stays the normal abort (RTL, [M11]). The arm switch is the
last resort.

### 12.3 Check of the switch before each flight

Do this on the ground, with the propellers on and nobody near the vehicle.

1. Arm switch low before the battery is connected.
2. Mode switch at ALT_HOLD. Arm switch high: the motors turn at idle.
3. Arm switch low: the motors stop at once. Wait for the disarm (5 s or
   less).
4. If the motors do not stop at once, do not fly.

### 12.4 SITL results (simulated, Provisional)

Pinned SITL 4.7.0, `copter.parm`, the default quad, speedup 2, 2026-11-28.
Each case has 2 runs, and the 2 runs agree unless the table says something
different. The defaults file had these baseline lines: `RC5_OPTION`,
`RC6_OPTION`, `RC7_OPTION`, `RC8_OPTION`, `DISARM_DELAY`, `ARMING_RUDDER`,
`FLTMODE_CH`, `FLTMODE1` to `FLTMODE6`, `GUID_TIMEOUT`, `GUID_OPTIONS`,
`ARMING_SKIPCHK`, `FS_THR_ENABLE`, `FS_THR_VALUE`, `RC_FS_TIMEOUT`. The radio
was `RC_CHANNELS_OVERRIDE` from system 255 on SERIAL0, as in B-F46. Times
are FC time, from `RC_CHANNELS` (the FC reads the channel) to
`SERVO_OUTPUT_RAW` (motor outputs), both at 50 Hz. The time between the
transmitter and the FC is not in these numbers. The scratch scripts are not
in the repo. `test_f_emergency_stop.py` keeps one flight as a SITL test,
with the arm that fc_link itself writes. It passed 2 times, and it failed
1 time on purpose, with `RC5_OPTION` 0 in the file.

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
| The same override from system 1 (the Cubie's system ID) | Accepted. Channel 5 reads 2000 us and the FC arms in ALT_HOLD. 3 s after the last override the channel is back at 1000 us (point 3 of 12.6) |
| The same override from system 1, with `RC_OPTIONS` 8738 in the defaults file (bit 1 added: ignore MAVLink overrides) | Ignored. Channel 5 stays at 1000 us and the FC does not arm. The radio switch still arms. The overrides still count as a sign of life from system 1 |
| The heartbeat stops, but overrides from system 1 continue (8 s) | No failsafe. `GCS Failsafe` comes 2.9 s after the last override |
| The radio played by overrides from system 1: GUIDED hover, the heartbeat stops for 10 s | No failsafe and no RTL: the overrides hold it off. The stop then acts as before (0.20 to 0.24 s) |

So a SITL test that has the companion-loss lines must not play the radio
with `RC_CHANNELS_OVERRIDE`. From system 255 the FC ignores it. From
system 1 the FC takes it for the companion: the failsafe can then not
start. SITL's RC input port (UDP 5501 + 10 times the instance number, 16
values of 2 bytes) is a receiver input and has neither problem.

One closed-loop harness flight with the three lines (S1, probe seed
3803085710, speedup 2, 1 job): pass, landed, the recording replays. The
committed harness cannot fly it, because its pilot uses channel 5 as the
mode switch. A scratch script put the mode switch on channel 6 and the arm
switch on channel 5 for that run, with the order of section 12.2. The same
script gave the three "do not use" results of section 12.2 (1 run each).
Contract finding B-F58 has the detail and says what the harness needs.

### 12.5 Bench check (propellers off)

Do this after step 6 of section 7, and again with motor power after step 9
if the owner chooses to power the motors. Mission Planner is on USB, and
its Messages tab is open.

1. Read the lines back: `RC5_OPTION` 165, `RC7_OPTION` 0, `DISARM_DELAY`
   10. Then look at each `RCn_OPTION` from 1 to 16: none is 31, 41, 153,
   154 or a second 165.
2. Radio Calibration screen: channel 5 shows about 1000 us at "disarmed"
   and about 2000 us at "armed". No other switch moves it.
3. Switch low. Try to arm from Mission Planner: the FC must refuse with
   `Arm: Motors Emergency Stopped`. Try the yaw stick: the same.
4. ALT_HOLD, switch high: `Arming motors`. Leave it: `Disarming motors`
   after 10 s. Set the switch low.
5. Switch high again. With motor power, increase the throttle a little so
   that the motors turn. Switch low: the motors must stop at once, and
   `Disarming motors` must come 5 s or less after it. Measure both times.
   Record how the AM32 ESC stops the motors (brake or free run).
6. Arm again, switch low, then high again after 1 s: the motors start
   again. The pilot must know this.
7. Arm again. Set the transmitter to off with the switch high. The FC must
   show `Radio Failsafe`. Look at channel 5 during the loss: it must not
   go to 1000 us, and the motors must not stop. If channel 5 goes low on a
   link loss, the vehicle would fall instead of RTL: find the receiver
   setting that makes it send nothing on a link loss, and do this step
   again. Set the transmitter to on with the switch high.
8. Power the FC with the switch high: `PreArm: Motors Emergency Stopped`
   must show. Set the switch low: the message must go away.
9. With a GPS position: mode switch to GUIDED, then switch high. The FC
   must show `Arm: Guided mode not armable` and must not arm. The same in
   RTL (`Arm: RTL mode not armable`).
10. Look at what the ExpressLRS transmitter module does when channel 5 is
    high (it takes channel 5 as its own "armed" state). Record anything
    that changes the link.

SITL cannot show these, so the bench is the first evidence: the real
channel values of the transmitter, the time from the switch to the FC, the
receiver's output on a link loss, the ESC and the motors.

### 12.6 Open points for the owner

1. **The explicit yes.** B-D10 is Provisional. The owner did not object on
   2026-11-28. He has not said yes.
2. **The launch order for an autonomous flight is not simple** (section
   12.2). The mission asks for the arm one time, and the FC refuses it
   while the stop is active. Two wrong orders end in a trial that cannot
   start, and one ends in a launch 10 s late with no new action. A possible
   change in the mission: it asks for the arm again while it waits in
   `LAUNCH` (E1-F11). Then "mode switch to GUIDED, then arm switch high"
   is the launch, and the arm switch is the last step. That is a contract
   change (T03, [M12]) and needs its own decision.
3. **A MAVLink device with system ID 1 can move the arm switch.** With
   `MAV_GCS_SYSID` 1 (B-D5) the FC accepts `RC_CHANNELS_OVERRIDE` from
   system 1, which is the Cubie's ID. An override of channel 5 arms the
   vehicle in ALT_HOLD, and it can hold the channel high against the
   pilot's switch. The companion software has no code that sends an
   override ([F7]). `RC_OPTIONS` bit 1 ("Ignore MAVLink Overrides", value
   2; the file would hold 8738) closes this in the FC: in SITL the FC then
   ignored the override, and the radio switch still armed (2 runs). The
   line is not set: it is outside B-D10.
4. **Channel 7.** B-F46 names `RC7_OPTION` 81 (Disarm) as a second choice.
   The file holds 0. Option 81 is not tested.
5. **The yaw stick.** `ARMING_RUDDER` 2 stays. The yaw stick arms and
   disarms while the switch is high. With `ARMING_RUDDER` 0 the switch is
   the only way to arm from the transmitter.
6. **A stop in flight ends in a fall.** After 5 s the FC is disarmed and
   the switch does not arm it again in the fall. Before 5 s the motors
   start again, but a stop of 1 s cost 21 m in SITL. The search altitude is
   10 m.
7. **The stop does not act during a radio failsafe.** The vehicle flies
   RTL. The switch position acts again when the link comes back.
