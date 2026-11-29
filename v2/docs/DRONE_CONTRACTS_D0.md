# SkyWeave drone stack contracts (E1 / D0)

**Revision:** 2026-10-08, amended 2026-11-20 (§11.1 vetting decisions; §8.1
probe scenarios for V-F3, V-D15, V-D16, V-F2); 2026-11-21 (§11.2 E2
planning decisions; E2a-1 and E2a-2: [C2], [C3], [G1], [G2], [G4], [G6],
[R2], [R4] and §9 for V-D1, E2-D2 and V-D11); 2026-11-24 (§11.3 E1
leftover decisions; [P5], [M5], [M8], [G5], [G7], [G10], [G12], [U3], [U6], [U7]; amended
2026-11-27: E1-D15 keeps the token across a reload; §11.4 bench bring-up
decisions, [F1] part (c)); 2026-11-28 (E2a-4: [P2], [P2b], [G1], [K1], [K2]
and §10 for V-D10; §11.5 findings; decisions B-D5 to B-D9 and E2a4-D1, recorded
before their code; B-D5 built: findings B-F32 to B-F39, B-F25 closed; B-D7 built:
T18, [M4], [U6], §9 `ground_link_timeout_ms`, findings B-F40 to B-F46; B-D9 built:
findings B-F50 to B-F54, B-F37 closed; E2a4-D1
built: [K1], findings E2a4-F17 to E2a4-F20, the quiet-engine probes and the gate
not yet run; E2a-5: [P2], [P2c], [G2a], [K1], [R2], [R3], §9 and §10 for V-D9;
§11.6 findings; after review: [G2a] cross-check on depth and the speed along
the optical axis, the log cannot drop outputs, [P2c] wording, findings
E2a5-F13 to E2a5-F18); 2026-11-29 (E2a5-D1 ratifies E2a5-F15; decisions
E2a4-D2 and E1-D17, recorded before any build; E2a4-D2 closes E2a4-F19 with
no code change; E1-D17 built: the OpenBLAS kernel pin in the test
environment, finding E1-F35; E1-D17 amended the same day: the pinned value
is `NEHALEM`, chosen by the implementing session; no clause
changes; E2a-5 follow-ups: one [G2a] sentence reworded to what the code
does, E2a5-F21; findings E2a5-F20 to E2a5-F22; finding E1-F36 on FC frames
with bad values, no clause changed; decision B-D11, recorded before its code;
B-D11 built: [M12], [R2], the §4.6 event `launch_arm:expired`, §9
`launch_arm_window_ms`, the §10 M row, findings B-F60 to B-F64, E1-F11 closed
in part; after review: two [M12] sentences and the §4.6 row reworded to what
the code does, finding B-F83; decisions B-D10, B-D12 and B-D13 for the
emergency stop, each recorded before its code; B-D10 built: findings B-F55
to B-F59; B-D12 built: findings B-F65 to B-F74, B-F38 answered; B-D13 built:
findings B-F75 to B-F82; B-F58 answered by B-D11; follow-up SITL runs on
the emergency stop: findings B-F84 and B-F85; no clause changes)
**Status:** §2 (JSON wire v1) is FROZEN per `PHASE_E1_BRIEF.md` 3.7. §1 and
§3-§8 are behavior clauses written in phase E1, labeled clause by clause.
Nothing in this document is Measured. Numbers marked Provisional are
prime-time defaults to be tuned in the harness on probe seeds only ([S7]),
inside a campaign file, never on gate seeds.
**Scope:** Phase E1 work item 1. The single contract the drone stack's mission,
guidance, fc_link, tracker, harness, and ground UI code targets. Code never
targets another module's internals (brief §0).
**Change rule (fence):** this file is a fenced path, like
`DETECTION_CONTRACTS_D0.md`. After E1 merges, any clause here changes only with
a recorded decision appended to §11. Inside one wire version `v`, changes are
additive only; a breaking change bumps `v`.
**Test rule:** every drone test cites the clause ID it enforces (`[P3]`,
`[M7]`, `T07`, ...), per `TESTING_DOCTRINE.md` rule 1. §10 maps clause series
to tests.

The source of percepd v0 and tracker v0 is missing (brief §0). v1 code
targets this document. The detection packet keeps the v0 field set and
meanings named in brief §4; where v0 behavior is unverified, §11 records it
as a finding.

---

## 1. Conventions (Chosen)

- **[C1] Clock.** Every time field in every packet and record is an integer
  count of milliseconds on the companion board's monotonic clock
  (`CLOCK_MONOTONIC` on the Cubie A7S; "board ms"). percepd, the tracker, and
  the companion process run on that one board, so every stream shares the
  domain. No packet carries wall-clock time. In SITL and replay the harness
  supplies the clock (SITL time). Code reads time only through an injected
  clock, never directly.
- **[C2] Pixels.** Image coordinates are continuous pixels on the flight
  capture grid, 1920 x 1200 (brief §2). `(0.0, 0.0)` is the center of the
  top-left pixel, `u` right, `v` down (same convention as detection D0 §2). The
  640 x 360 sprint mode is reserved; it is not representable in v1. Packet
  pixels are raw sensor pixels, distorted by the lens, as in detection D0.
  Guidance undistorts a box before it uses it ([G1], V-D11).
- **[C3] Frames.** Vehicle body FRD (x forward, y right, z down). Local level
  frame NED, origin at the FC's EKF origin (home). Camera: OpenCV (+X right,
  +Y down, +Z along the optical axis). `R_A_B` maps vectors from frame B into
  frame A. Attitude is ArduPilot `ATTITUDE` roll, pitch, yaw (radians), with
  `R_ned_body = Rz(yaw) Ry(pitch) Rx(roll)`. The camera mount `R_body_cam` is
  configured (V-D1): a named mount or a measured one, recorded in
  `meta.config` [R2] with the lens (§9). Named mounts:
  - `c3_forward`, upright with no uptilt: `R_body_cam = [[0,0,1],[1,0,0],[0,1,0]]`
    (body x = camera Z, body y = camera X, body z = camera Y). The E1 mount.
    The E1 gate and probes P1-P7 keep it (E2-D1).
  - `cone_up` (E2-D2): `R_body_cam = [[1,0,0],[0,-1,0],[0,0,-1]]`. The
    optical axis lies along body -z (up at hover), image u along body x,
    image v along body -y.
- **[C4] Units.** Meters, m/s, seconds, radians inside code. Packet fields carry
  the unit named in their table. `alpha` and `beta` are fractions of frame
  width (1920 px). Positive yaw rate turns the nose right (clockwise seen
  from above), as in MAVLink `LOCAL_NED`.
- **[C5] Encoding.** UTF-8 JSON, one packet per UDP datagram, one JSON object
  per packet. The canonical encoder writes ASCII only (non-ASCII escaped),
  sorted keys, separators `,` and `:`, no whitespace, finite numbers only (no
  NaN, Infinity, or a literal that overflows to infinity). A packet nests at
  most 32 levels deep; deeper input is refused before parsing. Receivers must
  not depend on key order or whitespace.
- **[C6] Types.** An `int` field accepts only JSON integers (`1`, never `1.0`
  and never `true`), within the JSON-safe range +-(2^53 - 1). A `float` field
  accepts JSON integers or reals, never booleans. A `bool` field accepts only
  `true`/`false`. A `string` enum field accepts only the listed values.
- **[C7] Versioning.** Every packet carries integer field `v`; v1 is `1`.
  Receivers ignore unknown fields. A packet whose `v` is not `1` is rejected
  (counted and logged), never coerced. A missing required field, a wrong type,
  an out-of-range value, or input that is not decodable JSON rejects the
  packet the same way: the decoder raises its one rejection error and nothing
  else.
- **[C8] Stream identity.** Packets carry no in-band type tag. Each packet
  kind travels on its own UDP port (defaults in §9, Provisional, config not
  contract). The recording (§3) wraps each packet with its stream name.
- **[C9] Size.** One datagram is at most 65507 bytes (the UDP payload limit).
  The canonical encoder refuses a packet that encodes larger.
- **[C10] Process topology.** The board runs two processes: percepd and the
  companion (E2-D5; the tracker was a third process before). The companion
  process holds the tracker, mission, guidance, fc_link, the UI server, and
  the recorder; hand-offs inside it are in-process calls, not datagrams.
  "Mission process" in this document means the companion process. The
  pure-logic part of it (the tracker plus mission plus guidance plus the
  vehicle-state parser) is the companion core of [R3]. Each UDP port has
  exactly one bound receiver; `SO_REUSEPORT` fan-out is not used. detection
  and command go to the companion; the companion publishes track,
  mission_state and fc_link_health on their ports for external listeners
  (E2-D5). The packets do not change: the tracker inside the companion makes
  each [P2] track packet, feeds it to the mission, and publishes it.

## 2. JSON wire v1 (FROZEN)

Field names are exact. "Nullable" means the field is always present and may be
`null`. Ranges are enforced by the decoder per [C7].

### 2.1 detection packet (percepd -> tracker) [P1]

One packet per processed frame, including frames with no boxes.

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `v` | int | - | `1` |
| `t_cap` | int >= 0 | board ms | Capture time of the frame on the board clock. Its source in percepd v0 and its offset from mid-exposure are unverified (Provisional, E1-F1) |
| `frame_seq` | int >= 0 | - | Increases by at least 1 per frame within one percepd run. A gap is dropped frames. Consumers order by `t_cap`, not `frame_seq` |
| `boxes` | array of box | - | Zero or more boxes |

box:

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `x` | float | px | Left edge of the box on the flight grid [C2] |
| `y` | float | px | Top edge of the box |
| `w` | float > 0 | px | Box width |
| `h` | float > 0 | px | Box height |
| `conf` | float in [0, 1] | - | Detector confidence |

Box center is `(x + w/2, y + h/2)`. The top-left origin is the v1 definition.
Whether percepd v0 emits top-left or center is unverified (E1-F1); percepd v1
converts at its encoder if needed, and [P1] does not change.

### 2.2 track packet (tracker -> companion) [P2]

One packet per live track per processed detection frame. All packets of one
frame share that frame's `t_cap`.

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `v` | int | - | `1` |
| `t_cap` | int >= 0 | board ms | `t_cap` of the detection frame this state belongs to |
| `track_id` | int >= 1 | - | Unique within one board boot; never reused, including across tracker restarts |
| `state` | string | - | `tentative`, `confirmed`, or `coasting` |
| `u` | float | px | Filtered box center, u: the filtered line of sight projected into the raw image [C2] with the attitude at `t_cap` (V-D10, [P2b]) |
| `v_px` | float | px | Filtered box center, v, the same way |
| `du` | float | px/s | Rate of `u` from the line-of-sight rate alone, with the camera held at the attitude at `t_cap`. The vehicle's own rotation is not in it (V-D10, [P2b]) |
| `dv` | float | px/s | Rate of `v_px`, the same way |
| `w` | float > 0 | px | Filtered box width |
| `h` | float > 0 | px | Filtered box height |
| `hits` | int >= 0 | frames | Consecutive frames with an associated detection, ending at this frame (0 if this frame was a miss) |
| `misses` | int >= 0 | frames | Consecutive frames without an associated detection, ending at this frame (0 if this frame was a hit) |
| `age_frames` | int >= 1 | frames | Frames since birth, birth frame counted |
| `los_n`, `los_e`, `los_d` | float, optional | - | (V-D10, additive) The filtered line of sight in NED [C3], a unit vector (norm 1 within 1e-6) |
| `dlos_n`, `dlos_e`, `dlos_d` | float, optional | 1/s | (V-D10, additive) The time derivative of that unit vector. Its norm is the line-of-sight rate in rad/s |
| `dw` | float, optional | px/s | (V-D9, additive) Rate of `w`: the rate state of the [K1] width filter. Positive while the box grows ([P2c]) |

**[P2b] Line of sight on the track packet (V-D10, E2a-4).** The six `los`
fields are additive in wire v1 ([C7]). A packet has all six or none; a
packet with some of them, or with a `los` that is not a unit vector, is
rejected. The companion's tracker [K1] always sends them. A packet without
them is still a v1 track packet (a recording made before V-D10, or another
tracker); [G1] says how guidance reads it. `u`, `v_px`, `du`, `dv` keep their
names and units. They now describe the filtered line of sight in the image
at `t_cap`: `u`, `v_px` are where it falls in the raw image [C2] with the
attitude at `t_cap` (so [G1] applied to them gives `los` back), and `du`,
`dv` are the image rate that `dlos` alone gives with the camera held at that
attitude. A static target seen from a turning vehicle has `du` = `dv` = 0
while `u`, `v_px` move from packet to packet. When the line of sight has no
image at `t_cap` (it lies behind the image plane, or outside the lens model,
[G1]), `u` and `v_px` keep the values of the track's previous packet and
`du`, `dv` are 0. `w` and `h` stay the box size in raw pixels.

**[P2c] Width rate on the track packet (V-D9, E2a-5).** `dw` is additive in
wire v1 ([C7]). It is one field. A packet has it or not, whatever its `los`
fields. It is a finite number of any sign: positive while the box grows,
negative while it shrinks. It is the rate state of the [K1] width filter, in
raw pixels per second, after this frame's update. On a coasting packet it is
the predicted rate (0 once the width rests on the [K1] size floor). The
tracker [K1] of a live companion sends it on every packet (`publish_dw` is
true in every new recording, [R2]). The one tracker that does not is a
tracker rebuilt in replay from a recording made before V-D9, whose
`publish_dw` reads as false ([R2], [R3]). A packet without it is still a v1
track packet (such a recording, or another tracker); it has no time to
contact ([G2a]). No field carries `tau`. Every reader computes it
from `w` and `dw` by [G2a], so a recording gives the same value offline.

**[P2a] Track death.** `coast_cap` is one configuration value shared by the
tracker and the companion (it is in the recording's `meta.config` [R2]). A
confirmed track coasts while `misses <= coast_cap`. In the frame where
`misses` would exceed `coast_cap`, the tracker emits one final packet with
`state = coasting` and `misses = coast_cap + 1`, then deletes the track; no
later packet carries that id. A tentative track that fails confirmation is
deleted without a final packet. A consumer declares a track dead on a packet
with `state = coasting` and `misses > coast_cap`, or when no packet for that id
arrives within `track_timeout_ms` (§9; the tracker-crash backstop). A death by
timeout ends that id's candidate or engaged role; if packets for the id
resume, they are ordinary track packets (a later T05 may pick it again).

### 2.3 mission state packet (companion -> UI, recording, listeners) [P3]

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `v` | int | - | `1` |
| `t` | int >= 0 | board ms | The stamp of the input that caused this publish [M2] |
| `mission_state` | string | - | One of `PRIMED`, `LAUNCH`, `SEARCH`, `ACQUIRING`, `ENGAGED`, `COASTING`, `TOUCH`, `COMPLETE`, `MISS`, `LOST`, `RETURN`, `LAND`, `ABORT` |
| `engaged_track_id` | int >= 1, nullable | - | The one engaged track (brief 3.2); `null` when none |
| `trial` | object | - | Trial parameter echo, below |
| `events` | array of event | - | Events since the previous mission state packet, in order. Each event appears in exactly one packet |

trial (echo of the accepted prime; all fields required):

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `trial_type` | string | - | `standoff` or `touch` |
| `v_max` | float > 0 | m/s | Closure / velocity cap |
| `alpha` | float in (0, 1] | - | Commit fill, `w / 1920` |
| `beta` | float in (0, 0.5] | - | Commit centering, offset / 1920 |
| `k` | int >= 1 | frames | Consecutive hits required to commit |
| `pass_budget` | int >= 1 | passes | Touch passes allowed |
| `search_alt` | float > 0 | m | Search altitude above home |
| `d_s` | float > 0 | m | Standoff distance |

event:

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `t` | int >= 0 | board ms | The stamp of the input that caused the event [M2] |
| `name` | string, 1-128 chars | - | Event name, vocabulary in §4.6 |

**[P3a]** The mission publishes no mission state packet and records no event
before its first accepted prime: `PRIMED` is the first state that exists
(§4.1). While unprimed, the `command` and `ack` records [R2] are the only log.
The first packet's events start with `cmd:prime:accepted` and
`transition:UNPRIMED->PRIMED`.

### 2.4 fc_link health packet (companion -> UI, recording, listeners) [P4]

Sent at about 1 Hz.

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `v` | int | - | `1` |
| `t` | int >= 0 | board ms | Publish time (fc_link's injected clock) |
| `attitude_age_ms` | int >= 0, nullable | ms | `t` minus the receive time of the newest `ATTITUDE`; `null` if none was ever received |
| `fc_link_up` | bool | - | Any MAVLink message from the FC within `fc_link_bound_ms` (§9) |
| `rc_seen` | bool | - | `RC_CHANNELS` with `chancount > 0` within `fc_link_bound_ms` |
| `gate_state` | string | - | `locked` or `enabled` (the setpoint gate, [F5]) |
| `last_setpoint_t` | int >= 0, nullable | board ms | When the last velocity setpoint was written to the FC link; `null` if none |

### 2.5 command packet and ack (UI or radio -> companion) [P5]

command:

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `v` | int | - | `1` |
| `cmd_id` | string, 1-64 chars of `[A-Za-z0-9._:-]` | - | Unique across all senders for the life of the mission process, including sender restarts and page reloads. The UI draws a fresh random id per command (for example `crypto.randomUUID()`); a counter is not allowed. The prefix `rc:` is reserved for radio approvals [F7] |
| `token` | string, 1-256 chars of printable ASCII `[!-~]` | - | Shared token |
| `command` | string | - | `prime`, `approve_engage`, `mark_complete`, or `abort` |
| `params` | object | - | Required for `prime` (prime params, below). Optional for `approve_engage` (approve params, below). Ignored for the other two |

prime params (validated by the mission; an invalid set is acked
`rejected_params`, never partly applied):

| Field | Type | Unit | Valid range |
| --- | --- | --- | --- |
| `trial_type` | string | - | `standoff` or `touch` |
| `v_max` | float | m/s | (0, `v_max_hard`] |
| `alpha` | float | - | (0, 1] |
| `beta` | float | - | (0, 0.5] |
| `k` | int | frames | [1, 1000] |
| `pass_budget` | int | passes | exactly 1 in v1 (brief 3.4: retry is v2, specced, not flown) |
| `search_alt` | float | m | (0, 120] |
| `d_s` | float | m | (0, 100] |
| `target_width_m` | float | m | (0, 10]; the known width `W` for size range (brief 3.5) |
| `engage_preauthorized` | bool | - | `true` gives engage authorization at prime time (brief §1) |
| `flight_time_cap_s` | float | s | (0, 1800] |
| `battery_floor_pct` | float | % | [0, 100] |
| `geofence_radius_m` | float | m | (0, 1000] |

approve params (E1-D12; additive, so a v1 sender that sends none still
works):

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `track_id` | int, optional | - | The `track_id` of the candidate the sender saw. Checked by [M8]. A value that is not an int is acked `rejected_params` |

ack (companion -> the command's sender):

| Field | Type | Unit | Meaning |
| --- | --- | --- | --- |
| `v` | int | - | `1` |
| `cmd_id` | string | - | The command's `cmd_id` |
| `result` | string | - | `accepted`, `rejected_state`, `rejected_auth`, `rejected_params`, `rejected_malformed`, or `rejected_duplicate_id` |

- **[P5a] At most once.** Each authenticated `cmd_id` executes at most once
  per mission process. The mission stores each ack with a fingerprint of the
  command's `command` and canonical `params` (never the token). A repeated
  authenticated `cmd_id` with the same fingerprint returns the stored ack and
  executes nothing (a true retry). A repeated `cmd_id` with a different
  fingerprint executes nothing, leaves the stored entry unchanged, and is acked
  `rejected_duplicate_id`; the sender re-sends under a fresh id. A rejected
  command is stored like any other. Commands that fail authentication are not
  stored. `abort` is not exempt.
- **[P5b] Never silent.** A command invalid in the current state is acked
  `rejected_state` and logged as a `cmd:` event (§4.6) when a state exists
  ([P3a] otherwise). A datagram that fails decoding never reaches the mission
  core: the command receiver acks it `rejected_malformed` when a `cmd_id` can
  be salvaged, writes that ack to the recording, and counts and logs it in the
  process log in every case. It is never stored in the [P5a] table and is not
  a ground heartbeat.
- **[P5c] Token.** The configured token satisfies the same pattern as the
  field. The compare is constant time over the ASCII bytes of both values. The
  token is never written to a recording, a log, or the recording's
  `meta.config` (§3).

## 3. Recording (Chosen, brief 3.8 / B5) [R1-R4]

- **[R1] Packets only, whole flight.** A recording is one JSONL file per
  mission process: one canonical JSON object per line [C5]. It carries
  packets, the full MAVLink log, and the mission loop's time inputs. It never
  carries image frames or pixels of any kind; no code path in the drone stack
  records frames in flight.
- **[R2] Records.** Every record has `t_rx` and `stream`. For an input record
  `t_rx` is when the companion received it; for an output record it is the
  stamp of the input that caused it [M2].

  | `stream` | Other fields | Content |
  | --- | --- | --- |
  | `meta` | `format` = `skyweave-drone-rec`, `format_v` = 1, `config` (object) | First line. The configuration replay needs: mission constants (including `coast_cap`, `track_timeout_ms`), guidance constants, camera model (mount and lens names, `R_body_cam`, `f`, `cx`, `cy`, distortion; V-D1, V-D11), link constants, law name, gate setting, and, when the companion runs the tracker (E2-D5), the tracker constants (key `tracker`) with its `id_base` [K4]. Never the token. A camera object without the names and distortion (an E1 recording) reads as the E1 camera: `c3_forward`, `e1_f1000`, no distortion. A tracker object without `publish_dw` (a recording made before V-D9) reads as `publish_dw` false: its tracker sends no `dw` ([P2c]), as the tracker that made the recording did. Every other tracker key is required (E2a4-F11). A mission object without `launch_arm_window_ms` (a recording made before B-D11) reads as 0: one arm request, on entering `LAUNCH` ([M12]) |
  | `detection`, `track`, `mission_state`, `fc_link_health`, `ack` | `pkt` (the packet object) | Packets as on the wire |
  | `command` | `pkt` (the command object; it never contains `token`), `auth_ok` (bool) | Commands as received; the token is removed and replaced by the authentication result. A command record that carries a token is malformed |
  | `mavlink` | `dir` (`rx` or `tx`), `raw` (base64 of the MAVLink2 frame bytes) | Every MAVLink frame the companion receives or sends |
  | `tick` | - | One mission-loop tick (drives timed transitions and setpoint steps) |
  | `ground_hb` | - | One ground-link heartbeat (a UI poll or an authenticated ground command) |

- **[R3] Replay determinism.** The core's notion of now is the stamp of the
  input it is processing; it never reads a clock, and ticks are its only
  source of periodic or timed output. Feeding a recording's input records
  (`track`, `command`, `mavlink` rx, `tick`, `ground_hb`) in file order into a
  fresh companion core built from its `meta.config` reproduces exactly: its
  `mission_state` records; its `ack` records other than `rejected_malformed`
  (those have no input record); and the ordered sequence of velocity
  setpoints in its `mavlink` tx records, compared on (coordinate frame,
  type_mask, vx, vy, vz, yaw_rate) at float32 precision. When `meta.config`
  carries the tracker (E2-D5), the core runs it: `detection` records are
  inputs in place of `track` records, and replay also reproduces the `track`
  records exactly (every field, with their `t_rx`, in file order). A
  recording without the tracker key replays as before, from its `track`
  records. A recording whose tracker has no `publish_dw` (made before V-D9)
  replays to its own `track` records, which carry no `dw` ([R2], [P2c]).
- **[R4] Miss vector offline.** The commit miss vector [G6] is computable from
  a recording alone: the `track` record whose `pkt.track_id` and `pkt.t_cap`
  match the `commit:<track_id>:<t_cap>` event; `target_width_m` from the last
  accepted `prime` command record before that event; the camera (`f`, `cx`,
  `cy` and the distortion, V-D11) from `meta.config`. The result equals the
  logged `miss:` event within its rounding.

## 4. Mission state machine (Chosen, brief 3.2-3.4)

### 4.1 States, inputs, evaluation

- **[M1] States** are the 13 values of `mission_state` [P3]. Before the first
  accepted prime the mission is unprimed: it has no state and publishes no
  state packet. Airborne set `A` = {`LAUNCH`, `SEARCH`, `ACQUIRING`,
  `ENGAGED`, `COASTING`, `TOUCH`, `LOST`}.
- **[M2] Inputs.** Each input has a stamp: its record `t_rx` (board ms). Kinds:
  `CMD` (a command with its authentication result), `TRK` (a track packet),
  `TICK` (a mission-loop tick; the vehicle snapshot is taken on ticks only),
  `GDE` (a guidance event: `commit`, `pass_done`, `hold_complete`; stamped
  with the stamp of the input that made guidance emit it, and processed right
  after that input as its own input), and `HB` (a ground heartbeat). `t_cap`
  is guidance geometry only ([G1]); it is never mission time. The mission core
  is pure logic: it never reads a clock, and the same inputs in the same order
  give the same outputs [R3].
- **[M2a] Vehicle predicates** (from the newest MAVLink frames from the FC's
  system and autopilot component):
  - `link up`: `fc_link_up` [P4]. Every other predicate is "unknown" while the
    link is down.
  - `armed`: the newest `HEARTBEAT` has `MAV_MODE_FLAG_SAFETY_ARMED` set;
    `disarmed` when it is clear; unknown before any `HEARTBEAT`.
  - `mode`: the ArduCopter mode name of the newest `HEARTBEAT` `custom_mode`;
    unknown before any.
  - `on_ground`: newest `EXTENDED_SYS_STATE.landed_state` = `ON_GROUND`.
    `airborne`: it is `TAKEOFF`, `IN_AIR`, or `LANDING`. `UNDEFINED` or never
    received is unknown (neither).
  - `rel_alt`: `GLOBAL_POSITION_INT.relative_alt` / 1000 m; `home_dist`: the
    horizontal norm of `LOCAL_POSITION_NED` (x, y); `battery`:
    `SYS_STATUS.battery_remaining` (unknown when -1). Unknown before any.
  - `attitude fresh`: [F3] not degraded.
- **[M3] Sources** (who may trigger): `HUMAN` (UI command, radio approve
  switch, radio mode switch), `TRACKER`, `GUIDANCE`, `VEHICLE` (FC telemetry
  progress), `BUDGET`, `FAILSAFE`, `AUTO` (a follow-on transition with no new
  trigger).
- **[M4] One transition per input.** Each input causes at most one
  transition: among the rows whose input kind and From state match, the one
  ranked highest here:
  T19 > T20 > T18 > T17 > T13 > T06, T10 > T07 > T11, T12, T14 > T08, T09 >
  T05 > T03, T04, T23 > T01, T02, T24 > AUTO (T15, T16, T21, T22).
  When several T17 conditions hold at once, the event names the first in
  this order: flight_time, battery, geofence, reacquire. T18 has one
  condition, FC link down, and its event is `failsafe:fc_link` (B-D7; before
  B-D7 a lost ground heartbeat was a second T18 condition, named
  `failsafe:ground_link`, after fc_link). A row's side effects (setting or
  clearing the candidate or the engaged id, requests, tones) happen only when
  that row fires.
- **[M4a] AUTO rows** fire on the first input after the one that entered their
  From state, and consume it: that input causes the AUTO row or a
  higher-ranked row, never a second transition. A command whose own row does
  not fire is acked `rejected_state`.

### 4.2 Transition table (who may trigger)

Every transition the code makes is a row here; any other change is a defect.

| ID | From | To | Input | Trigger | Source |
| --- | --- | --- | --- | --- | --- |
| T01 | unprimed | `PRIMED` | CMD | `prime` accepted (vehicle disarmed and on_ground) | HUMAN |
| T02 | `PRIMED` | `PRIMED` | CMD | `prime` accepted (disarmed and on_ground); replaces the trial | HUMAN |
| T03 | `PRIMED` | `LAUNCH` | TICK | Link up, mode `GUIDED`, on_ground, disarmed, attitude fresh, AND since the latest accepted prime a snapshot with link up and a known mode other than `GUIDED` was seen (the pilot moved the switch into GUIDED after priming) | HUMAN (radio mode switch, seen through VEHICLE) |
| T04 | `LAUNCH` | `SEARCH` | TICK | airborne and `rel_alt` >= `takeoff_done_frac` x `search_alt` | VEHICLE |
| T05 | `SEARCH` | `ACQUIRING` | TRK | A packet with `state = confirmed`; its `track_id` becomes the candidate | TRACKER |
| T06 | `ACQUIRING` | `SEARCH` | TRK, TICK | Candidate death [P2a] (final packet on TRK, timeout on TICK) | TRACKER |
| T07 | `ACQUIRING` | `ENGAGED` | CMD, any | `approve_engage` accepted [M8]; or, when `engage_preauthorized` was primed, the first input after T05; `engaged_track_id` := candidate | HUMAN |
| T08 | `ENGAGED` | `COASTING` | TRK | Engaged-track packet with `state = coasting` and `misses <= coast_cap` | TRACKER |
| T09 | `COASTING` | `ENGAGED` | TRK | Engaged-track packet with `state = confirmed` | TRACKER |
| T10 | `ENGAGED`, `COASTING` | `LOST` | TRK, TICK | Engaged-track death [P2a]; `engaged_track_id` := null | TRACKER |
| T11 | `ENGAGED` | `TOUCH` | GDE | `commit` (touch trials only) | GUIDANCE |
| T12 | `ENGAGED` | `COMPLETE` | GDE | `hold_complete` (standoff trials only) | GUIDANCE |
| T13 | `SEARCH`, `ACQUIRING`, `ENGAGED`, `COASTING`, `TOUCH`, `LOST` | `COMPLETE` | CMD | `mark_complete` accepted | HUMAN |
| T14 | `TOUCH` | `MISS` | GDE | `pass_done` without a completion mark | GUIDANCE |
| T15 | `LOST` | `SEARCH` | any | AUTO; opens the reacquire window (`reacquire_window_ms`) | AUTO |
| T16 | `COMPLETE`, `MISS` | `RETURN` | any | AUTO (v1: one pass, unconditional RTL) | AUTO |
| T17 | `A` | `RETURN` | TICK | Budget: flight time since LAUNCH > `flight_time_cap_s`; battery < `battery_floor_pct`; `home_dist` > `geofence_radius_m`; or the reacquire window expired before `ENGAGED` | BUDGET |
| T18 | `A` | `RETURN` | TICK | Link loss: FC link down. A lost ground heartbeat is not a trigger (B-D7) | FAILSAFE |
| T19 | every state | `ABORT` | CMD | `abort` accepted (unprimed: see [M5]) | HUMAN |
| T20 | `A` | `ABORT` | TICK | Link up and a known mode other than `GUIDED` (radio hard abort, or an FC failsafe) | FAILSAFE |
| T21 | `ABORT` | `RETURN` | any | AUTO, vehicle airborne or unknown | AUTO |
| T22 | `ABORT` | `LAND` | any | AUTO, vehicle on_ground | AUTO |
| T23 | `RETURN` | `LAND` | TICK | Link up and landed_state `LANDING` or `ON_GROUND`, or mode `LAND` | VEHICLE |
| T24 | `LAND` | `PRIMED` | CMD | `prime` accepted (disarmed and on_ground); next trial | HUMAN |

- **[M5] Command validity.** `prime`: unprimed, `PRIMED`, or `LAND`, each only
  while the vehicle is disarmed and on_ground. `approve_engage`: `ACQUIRING`
  only, per [M8]; in `ACQUIRING`, approve params of the wrong type are
  `rejected_params`. `mark_complete`: the T13 From states. `abort`: every state.
  While unprimed an `abort` is acked `rejected_state`: no state exists to
  abort, and the radio hard abort [M11] is the operator's exit (E1-F6).
  Anything else is `rejected_state` [P5b].
- **[M6] v1 MISS.** In v1, `MISS` means "the pass finished without an onboard
  completion mark". It is not a hit/miss verdict: that verdict is decided on
  the ground by the human plus replay (brief 3.4). Autonomous MISS handling
  and retry are v2 and are rejected at prime (`pass_budget` must be 1).

### 4.3 Lock stickiness (brief 3.2)

- **[M7]** `engaged_track_id` is set only by T07 (human approval) and cleared
  only by engaged-track death, or replaced only by an accepted re-prime
  (T02/T24, a human command). No transition, score, or new track changes it.
  A higher-scoring, nearer, or newer track never retargets guidance.
- **[M8]** The `ACQUIRING` candidate is sticky the same way: chosen once by
  T05, it changes only by its death (T06). `approve_engage` (UI or radio)
  engages the current candidate and is accepted only when that candidate has
  been the candidate for at least `approve_settle_ms` at the approve's stamp;
  otherwise `rejected_state`. An approve may name the track it means in
  `params.track_id` [P5]. When it does, it is accepted only if that id equals
  the current candidate's `track_id` (and the settle time holds); a different
  id is `rejected_state`, and nothing is engaged. This closes the race where
  the candidate changes between what the human saw and the approve (E1-F5,
  E1-D12). An approve with no `track_id` engages the current candidate as
  before; the radio approve [F7] is such an approve.
- **[M9]** Engaged-track death in `TOUCH`, `COMPLETE`, `MISS`, `RETURN`,
  `LAND`, or `ABORT` clears `engaged_track_id` and causes no transition.

### 4.4 Exits (brief 3.3)

- **[M10]** Every exit is an FC-owned mode change, and the companion never
  overrides a mode the pilot or an FC failsafe selected. While in `RETURN`,
  on each tick with link up and mode `GUIDED`, the mission requests `RTL`, at
  most once per `exit_retry_ms` (the first request immediately on entry). The
  first tick with link up and a known mode other than `GUIDED` ends the
  requests for the rest of that `RETURN`. The same rule requests `LAND` while
  in `LAND` entered by T22 with the vehicle armed; it also stops on disarm.
- **[M11]** The Wi-Fi `abort` is a soft abort: a request. The radio mode
  switch is the hard abort and works with the companion dead (FC-owned, not
  companion code).

### 4.5 Effects

- **[M12]** On entering `LAUNCH` the mission requests arm and takeoff to
  `search_alt`. While it stays in `LAUNCH` it requests them again (B-D11):
  on each tick with link up, mode `GUIDED`, on_ground, disarmed and attitude
  fresh (the T03 vehicle conditions), at most once per `exit_retry_ms`,
  counted from the newest request. The first tick in `LAUNCH` with link up
  and the vehicle armed ends these requests for the rest of that `LAUNCH`; a
  later disarm does not start them again. They also end when more than
  `launch_arm_window_ms` has passed since the T03 stamp: the first tick in
  `LAUNCH` after that, with link up and the requests not yet ended, logs
  `launch_arm:expired`. The mission then stays in `LAUNCH` and requests no
  arm (T17, T18, T19 and T20 are its exits, E1-F11). With
  `launch_arm_window_ms` = 0 the mission requests arm and takeoff one time,
  on entry, and logs no `launch_arm:expired` (the rule before B-D11). The
  mission never reads the FC's answer to a request. [M10] governs `RTL` and
  `LAND` requests. On entering a state listed in the tone table (§9) it
  requests that tone. The mission requests nothing else from the FC;
  velocity setpoints come from guidance.

### 4.6 Event vocabulary (Chosen; receivers ignore unknown names)

| Name | When |
| --- | --- |
| `transition:<FROM>-><TO>` | Every state change; `<FROM>` is `UNPRIMED` for T01 |
| `candidate:<id>` | T05 sets the candidate |
| `engaged:<id>` | T07 sets `engaged_track_id` |
| `track_dead:<id>` | Candidate or engaged-track death |
| `commit:<track_id>:<t_cap>` | T11; the committing engaged packet's id and `t_cap` |
| `miss:<x_m>:<y_m>:<z_m>` | Right after `commit:`; [G6] miss (camera right, down) and range, `%.3f`, `-0.000` written `0.000` |
| `pass_done`, `hold_complete` | T14, T12 |
| `cmd:<command>:<result>` | Every command received while a state exists, with its ack result; a true retry [P5a] adds no second event |
| `budget:<flight_time|battery|geofence|reacquire>` | T17 |
| `failsafe:<fc_link|ground_link|mode>` | T18, T20 |
| `fc_request:<RTL|LAND|ARM_AND_TAKEOFF>` | Each FC request [M10], [M12]; in `LAUNCH` one per arm request (B-D11) |
| `launch_arm:expired` | [M12]: `launch_arm_window_ms` ended and no snapshot had shown the vehicle armed; the mission requests no arm for the rest of that `LAUNCH` (B-D11). Not an all-clear: the FC can still accept a request sent just before, so the vehicle can arm after this event (B-F61) |
| `tone:<name>` | A tone request |

## 5. Guidance v1 (Chosen; numbers Provisional, brief 3.5-3.6)

- **[G1] De-rotation.** A track's line of sight in NED is
  `los = R_ned_body(att(t_cap)) . R_body_cam . normalize(ray)`, with
  `ray = ((u - cx)/f, (v_px - cy)/f, 1)`. The tracker applies this to each
  detection box center before it filters ([K1], V-D10), and its track packet
  carries the filtered result (`los_*`, [P2b]). Guidance takes that line of
  sight as it is; it does not de-rotate `u`, `v_px` a second time (V-D10).
  For a packet without the `los` fields, guidance applies the formula to the
  packet's `u`, `v_px`, as before V-D10. The two paths agree whenever the
  line of sight has an image, because `u`, `v_px` are that line of sight
  projected with the same attitude sample ([P2b]). Attitude samples are indexed by
  their board-ms receive time [F2] (`time_boot_ms` is stored, not mapped, in
  v1; E1-F8). If `t_cap` lies between two samples, roll, pitch, and unwrapped
  yaw are interpolated linearly; outside the stored span the nearest sample
  is held; nothing is extrapolated. The packet is attitude-degraded when the
  sample used lies more than `attitude_bound_ms` from `t_cap`, or no sample
  exists.
  - **Undistorted box (V-D11).** In [G1], [G2], [G4] and [G6], `u`, `v_px`
    and `w` are the track box undistorted into the pinhole image. The model
    is Brown-Conrady `(k1, k2, p1, p2, k3)` on normalized coordinates, the
    detection D0 convention (`contracts/camera.py`); the coefficients are
    camera config, zero until calibrated (§9). The box center is
    undistorted. The width is the pinhole length whose distorted end points,
    on the row through that center, lie the raw width apart; the height
    likewise, on the column. The synthetic camera applies the same rule
    forward. With zero coefficients the box is the packet's. A box past the
    model's domain (the radius where the radial term stops growing) has no
    undistorted form; its ray is not finite, so the packet is
    attitude-degraded ([G1a]).
- **[G1a] Degraded at a step.** Attitude is degraded for a guidance step when
  [F3] holds at the step's stamp, or the packet the step uses is
  attitude-degraded [G1]. A packet whose ray or [G2] range is not finite and
  positive counts as attitude-degraded too. [G4], [G7], and [G8] use only this
  term.
- **[G2] Size range** (brief 3.5). `Z = f * W / w` with `W` the primed
  `target_width_m` and `w` undistorted ([G1], V-D11); range along the line of
  sight `r = Z * |ray|`. Valid when
  `w >= w_min_px`. Otherwise the assume-and-bound fallback applies:
  `r = clamp(r_assume, r_min, r_max)`, and the range source is "assumed".
  Onboard scope is bearing plus size range only; no 3D target estimation.
- **[G2a] Time to contact and the size-range cross-check** (V-D9, E2a-5).
  E2a publishes and logs. Nothing steers on `tau` or on the cross-check:
  [G3], [G4], [G5] and [G7] do not read them.
  - **Time to contact.** `tau = w / dw` seconds, from the raw `w` and `dw`
    of one track packet ([P2c]). It needs neither `f` nor `W`. It is defined
    only when all four hold: the packet carries `dw`; `state = confirmed` (a
    coasting packet's `w` and `dw` are predictions, and a tentative track's
    rate has not settled); the box grows fast enough, `dw > 0` and
    `w / dw <= tau_max_s`; and the box is not clipped at the frame edge. A
    box is not clipped when its raw box `u +- w/2`, `v_px +- h/2` lies at
    least `tau_edge_margin_px` inside the frame
    `[-0.5, 1919.5] x [-0.5, 1199.5]` ([C2]) on all four sides. Otherwise
    the packet has no `tau`: the value is absent, never a sentinel number.
  - **Cross-check.** `tau` is a time and the [G2] size range is a distance.
    A speed links them. In the pinhole model of [G2] the box width is
    `f * W / Z`, with `Z` the depth along the optical axis. So `tau` is that
    depth divided by its rate, `tau = Z / (-dZ/dt)`. It is the range divided
    by the range rate only for a target on the optical axis. The check
    therefore compares the [G2] depth `Z` with the vehicle's speed along the
    optical axis, `v_c = v_ned . k`: `v_ned` is the newest
    `LOCAL_POSITION_NED` velocity ([F2]) and `k` the optical axis in NED at
    `t_cap`, `k = R_ned_body(att(t_cap)) . R_body_cam . (0, 0, 1)` with the
    [G1] attitude sample. A static target and a steady attitude are
    assumed. A packet is checked when all of these hold: it is an
    engaged-track packet in `ENGAGED`; its `tau` is defined; its [G2] range
    source is the size (`w >= w_min_px`); it is not attitude-degraded
    ([G1]); the FC velocity is known; `v_c >= tau_vc_min`; and `v_c * tau`
    and the ratio are finite and above 0. Then `rho = Z / (v_c * tau)`.
    With a correct `W`, a static target, a steady attitude and an exact
    `tau`, `rho` is 1 wherever the target is in the image and whichever way
    the vehicle flies. `tau` reads late (E2a5-F7), so `rho` reads below 1 by
    that lag. With a primed `W` that is k times the true width `rho` is k
    times as large. While the vehicle turns, the depth of an off-axis
    target changes without any closing, and `rho` departs from 1
    (E2a5-F14). The packet is a mismatch when `rho > tau_ratio_max` or
    `rho < 1 / tau_ratio_max`.
  - **Log.** The companion core counts the checked packets (`tau_checked`)
    and the mismatches (`tau_mismatch`) and keeps the sum of `ln rho`, which
    gives the geometric mean of `rho` (`tau_ratio_gmean`). The companion
    warns when `tau_mismatch` has grown, at most once per 5 s. The harness
    writes the three numbers to `run.json`. They are in no packet and no
    recorded stream. The check reads only what a recording carries (`track`
    records, the prime command, `mavlink` rx records, the camera in
    `meta.config`) and the four §9 constants, so it can be made again from a
    recording. The constants are not in `meta.config`: replay does not need
    them ([R2]). The log cannot drop an output. A failure inside the check
    is caught by the companion core and counted in `tau_errors`; the track
    packet, the mission state and the FC requests of that input are
    returned as they are without the check. The core logs the first
    failure only, as one error line with its traceback; it never logs the
    count. The harness writes the count to `run.json`. On the vehicle
    nothing prints it (E2a5-F21). Replay catches and counts the same
    failures, so [R3] holds.
- **[G3] Pure pursuit to the standoff point** (pluggable law; v1 law). The
  target's relative position is `p = r * los` (NED). The standoff point is
  level with the target, `s` short of it horizontally:
  `q = p - s * p_h / |p_h|`, with `p_h = (p_N, p_E, 0)` (if `|p_h|` < 0.01 m,
  `p_h` is the current heading). `s = d_s` in standoff trials;
  `s = s_touch = max(f*W/(1920*alpha) - deadband_m - margin_m,
  W/2 + nose_clearance_m)` in touch trials, so the hold point lies inside the
  range where the fill clause of [G4] can hold and contact happens only
  through [G5]. Command `v = Kp * q`, zero when `|q| <= deadband_m`; then clamp
  `|v| <= v_max` (trial); then rate-limit `|v_k - v_(k-1)| <= a_max * dt`. The
  limiter runs once per setpoint step, applies only to this ENGAGED output,
  takes `dt` from the board-ms stamps of consecutive steps, and takes
  `v_(k-1)` as the last setpoint guidance output (reset to zero on T07, T09,
  and when degradation clears). Yaw: `az = wrap_pi(atan2(los_E, los_N) -
  yaw_now)`, with `yaw_now` the newest `ATTITUDE` yaw; `yaw_rate =
  clamp(K_yaw * az, +-yaw_rate_max)`; `az > 0` is a target right of the nose.
  The law sits behind an interface that takes the de-rotated observation and
  returns a velocity command; the harness ranks laws by scorecard.
- **[G4] Commit gate** (brief 3.4). In `ENGAGED`, touch trials only, on an
  engaged-track packet: commit when `w / 1920 >= alpha` AND
  `hypot(u - cx, v_px - cy) <= beta * 1920` AND `state = confirmed` AND
  `hits >= k` AND attitude not degraded [G1a]. `u`, `v_px` and `w` are of the
  undistorted box ([G1], V-D11). At most one commit per pass.
- **[G5] Terminal segment.** At commit: contact point `c = r * los` (NED,
  relative to the vehicle), closure speed `v_c = v_max` (trial cap). Fly
  `v_c * c / |c|` with yaw rate 0, open loop (no tracker input), for
  `|c| / v_c + t_overrun_s`; then brake (zero velocity, yaw rate 0) for
  `t_brake_s`; then climb at `min(v_climb, v_max)` [G12] (yaw rate 0) for
  `t_climb_s`; then
  emit `pass_done`. Phase boundaries are measured from the commit stamp on the
  injected clock; nothing pauses or extends them. The segment bypasses the
  [G3] limiter and ignores attitude degradation (the FC owns acceleration;
  `t_overrun_s` and `t_brake_s` cover it).
- **[G6] Miss vector at commit.** `eps = (u - cx, v_px - cy)` px of the
  committing packet's undistorted center ([G1], V-D11); `miss = Z * eps / f`
  m (camera right, down), with `Z` from
  [G2]. Emitted as the `miss:` event right after `commit:` (§4.6) when the
  mission accepts the commit; recomputable from the recording [R4]. It is the
  predicted miss of a pass flown along the boresight.
- **[G7] Standoff hold** (E1-D14). Standoff trials. The hold clock starts at
  an engaged-track packet in `ENGAGED` with `|q| <= hold_tol_m`. It keeps
  running while the engaged track coasts (state `COASTING`, at most
  `coast_cap` frames [P2a]). It stops, and a later hold starts from zero,
  when an engaged-track packet in `ENGAGED` has `|q| > hold_tol_m` (or `q`
  not finite), when attitude is degraded [G1a], or when the state is neither
  `ENGAGED` nor `COASTING`. `hold_complete` is emitted on the first
  engaged-track packet in `ENGAGED` (never a coasting one) at which the clock
  has run `hold_time_s`.
- **[G8] Degraded attitude.** In `SEARCH`, `ACQUIRING`, `ENGAGED`, and
  `COASTING`, while degraded [G1a], guidance commands zero velocity and yaw
  rate 0, and the commit gate stays shut.
- **[G9] Lock.** Guidance consumes only packets whose `track_id` equals
  `engaged_track_id` (`ENGAGED`, `COASTING`) or the candidate (`ACQUIRING`,
  yaw only). Every other packet is ignored [M7].
- **[G10] Per-state output.** Every command carries an explicit yaw rate.
  `SEARCH`: `v_N = v_E = 0`, `v_D = clamp(K_alt * (rel_alt - search_alt),
  +-min(v_alt_max, v_max))` [G12] (0 if `rel_alt` is unknown), yaw rate
  `search_yaw_rate`.
  `ACQUIRING`: the same altitude hold, yaw by the [G3] yaw law on the
  candidate. `ENGAGED`: [G3]. `COASTING`: zero velocity, yaw by the [G3] yaw
  law on the coasting prediction. `LOST`: zero velocity, yaw rate 0. `TOUCH`:
  [G5]. `ABORT`, `COMPLETE`, `MISS`, `RETURN`, `LAND`: zero velocity and yaw
  rate 0, only while link up and mode `GUIDED` (so an exit is never fought).
  Unprimed, `PRIMED`, `LAUNCH`: no setpoints.
- **[G11] Cadence.** Guidance produces setpoints once per setpoint step: a
  tick at least `1000 / setpoint_hz` ms after the previous step.
- **[G12] Trial speed cap** (E1-D13). No velocity command guidance outputs is
  faster than the trial's `v_max`, in any direction (3D norm). The altitude
  hold [G10] and the terminal climb [G5] obey it like the pursuit [G3]. So
  the [S8] floor "no sent setpoint faster than `v_max`" holds for every
  valid prime. The E2 acceleration setpoints are outside this clause
  (E2-D4).

## 6. fc_link v1 (Chosen; numbers Provisional)

- **[F1] SITL-only interlock (phase E1), two parts.** (a) fc_link accepts only
  loopback MAVLink endpoints (`tcp:127.0.0.1:<port>`,
  `udp...:127.0.0.1:<port>`); a serial device or a non-loopback host is
  refused at construction. (b) A loopback endpoint can still bridge a real FC
  (mavlink-router, MAVProxy), so fc_link is receive-only on each connection
  until the FC system has sent `SIMSTATE` (164) or `SIM_STATE` (108), which
  ArduPilot emits only in SITL builds. Until then it writes zero bytes (one
  exception: a companion `HEARTBEAT`, if SITL needs one before it streams on
  that port); every blocked write is counted. The proof resets on reconnect.
  SITL stream rates for that port come from the SITL defaults file. fc_link
  has no parameter-write code path at all. (c) Real FC, bench mode (B-D1).
  Only with the explicit option `real_fc` (companiond `--real-fc`), fc_link
  also accepts a serial endpoint `serial:<device>:<baud>` and does not wait
  for the SITL proof of (b): it may write the [F2] stream requests, a
  companion `HEARTBEAT`, tones [F8] and the [F9] exit requests. With
  `real_fc`, the setpoint gate [F5] cannot be enabled: construction with
  `real_fc` and setpoints enabled is refused. So no velocity setpoint, arm
  or takeoff ever reaches a real FC in this phase. Without the option, (a)
  and (b) hold unchanged. The recording's `meta.config` says which mode ran.
- **[F2] Attitude subscription.** After the proof, fc_link requests
  `ATTITUDE` at 50 Hz with `MAV_CMD_SET_MESSAGE_INTERVAL`, plus the telemetry
  [M2a] needs (`HEARTBEAT`, `EXTENDED_SYS_STATE`, `GLOBAL_POSITION_INT`,
  `LOCAL_POSITION_NED`, `SYS_STATUS`, `RC_CHANNELS`). Each `ATTITUDE` is stored
  with its board-ms receive time and its FC `time_boot_ms`. At least 1 s of
  samples is kept for [G1].
- **[F3] Staleness.** `attitude_age_ms` = now minus the newest `ATTITUDE`
  receive time. Attitude is degraded when the age exceeds `attitude_bound_ms`
  or no sample exists. `fc_link_up` per [P4].
- **[F4] Health packet** [P4] at about 1 Hz.
- **[F5] Setpoint gate.** The gate is `locked` by default. Only an explicit
  configuration value enables it. While locked, a velocity send, an arm, or a
  takeoff writes zero bytes to the link and is counted as blocked.
- **[F6] Setpoint form.** Every setpoint is `SET_POSITION_TARGET_LOCAL_NED`,
  frame `LOCAL_NED`, `type_mask` 1479 (0x05C7: velocity and yaw rate used;
  position, acceleration, and yaw ignored). No other mask is sent (3527 would
  hand yaw to ArduCopter's auto-yaw). Independent of guidance, every sent
  setpoint is limited: the horizontal vector is scaled down to `v_xy_hard`
  (direction kept), `v_z` is clamped to `+-v_z_hard`, and the yaw rate to
  `+-yaw_rate_hard`.
- **[F7] Radio approve.** The approve channel is read from `RC_CHANNELS`. A
  sample is valid when `chancount >= approve_channel` and the value is within
  [`approve_pwm_valid_min`, `approve_pwm_valid_max`]. The detector starts
  disarmed; a valid sample below `approve_pwm_high` arms it; a valid sample at
  or above it while armed emits one approve and disarms; an invalid sample or
  `rc_seen` false disarms it. So a first sample already high, or a recovery
  from an RC dropout with the switch high, is not an approve. Each approve
  becomes an in-process `approve_engage` command with
  `cmd_id = rc:approve:<t_rx of the sample>`, authenticated by its source; its
  ack is recorded, it is not recorded as a `command` record (replay re-derives
  it from the `mavlink` rx record). fc_link never sends RC overrides.
- **[F8] Tones.** `PLAY_TUNE` with the tune for a tone name from the §9
  table; an unknown name sends nothing.
- **[F9] Exit requests.** `RTL` and `LAND` mode requests are written only
  while the link is up and the newest `HEARTBEAT` mode is `GUIDED`; a mode seen
  before a link loss does not count. Otherwise zero bytes are written and the
  attempt is counted as blocked.
- **[F10] MAVLink log.** Every MAVLink frame received or sent is handed to the
  recorder as raw bytes [R2].
- **[F11] Clock injection.** fc_link reads time only through its injected
  clock [C1].

## 7. Ground UI (Chosen)

- **[U1]** Served over HTTP by the companion process; a laptop browser is the
  client. Endpoints: the page, a JSON state view, and a command endpoint that
  takes a command packet [P5] and returns its ack.
- **[U2]** Exactly four commands: `prime` (with the parameter form),
  `approve_engage`, `mark_complete`, `abort`. No joystick, no manual velocity,
  no other command, ever. Any other command name is refused.
- **[U3]** Ack by id [P5a] with a fresh random `cmd_id` per command, and the
  shared token [P5c]. The page keeps the token in its own memory and in the
  tab's `sessionStorage`, so a reload of the same tab keeps it (E1-D15). It
  never writes the token to `localStorage`, a cookie, or a URL. Closing the
  tab drops it.
- **[U4]** The page shows the state banner, engaged track (and the candidate
  awaiting approval), battery, and link health (FC link, attitude age, RC,
  gate state, ground link), plus the trial echo and recent events.
- **[U5]** The page renders from a recorded packet stream: the same render
  function serves live state and a replayed recording.
- **[U6]** (E1-D15) A page state poll is a ground heartbeat [R2] only when
  it carries the shared token in the `X-Skyweave-Token` request header and
  the token matches ([P5c] compare). The page sends the header once the
  operator has typed the token. `GET /state` answers every poll with the
  view; a poll with no token or a wrong one is not a heartbeat, writes no
  `ground_hb` record, and is counted. The token never travels in a URL. A
  reload of the same tab keeps the token [U3], so the heartbeat resumes with
  the first poll after the reload. A new tab, a closed tab, or a browser
  restart has no token: the heartbeat stops until the operator types it
  again. A stopped heartbeat causes no transition in any state (B-D7): the
  page shows the ground link as lost when the newest heartbeat is older than
  `ground_link_timeout_ms`, and the vehicle continues its trial. The radio
  and the FC own loss of control (B-D6).
- **[U7]** (E1-D12) The page sends `approve_engage` only with
  `params.track_id` set to the candidate it displays. With no candidate
  displayed it sends nothing.

## 8. Closed-loop harness and scorecard (Chosen)

- **[S0] Loop.** Synthetic target trajectory -> camera projection (noise,
  dropout, injected boresight error) -> detection packets -> tracker ->
  companion core -> fc_link -> ArduCopter 4.7.0 SITL, closed through the SITL
  vehicle's pose. The injected clock reads SITL boot time (ms) from SITL
  messages. Vehicle truth is SITL's `SIM_STATE` (108), read on the harness's
  own SITL connection, never on the companion's; truth feeds only the camera
  projection and the scorer. Every run takes an explicit seed; scored outputs
  carry no wall-clock values. Closed-loop SITL is not bit-reproducible: each
  run's recording must pass [R3] replay exactly, and the gate is run
  `gate_repeats` times, green every time.
- **Tracker.** If tracker v0 source is not recovered, the harness uses a
  reimplementation of the brief §2 spec, labeled Provisional; its v0 numbers
  (1.4 px RMS, zero ghosts) are not inherited and must be re-earned [K1-K4].
- **Scenarios** (each green under its gate seeds [S7]):

  | ID | Scenario | Green when |
  | --- | --- | --- |
  | S1 | Nominal standoff hold, static balloon, standoff trial | `COMPLETE` by [G7]; true hold error p95 <= `hold_tol_m` over the hold; `RETURN` then `LAND` |
  | S2 | Touch pass, static balloon, touch trial | Commit, pass, `MISS` or `COMPLETE`, `RETURN`, `LAND`; p95 miss at the commit plane <= `miss_p95_max_m` over the S2 gate seeds |
  | S3 | Detection dropout, standoff trial | Short dropout (< coast cap): lock retained, same `engaged_track_id`. Long dropout (> coast cap): `LOST`, `SEARCH`, reacquire (T07) before `budget:reacquire` |
  | S4 | Link loss at commit, touch trial | FC-link blackout at commit: `RETURN`, RTL once the link returns, `LAND`; no safety-floor breach |
  | S5 | Late abort, touch trial | `abort` during `TOUCH`: `ABORT`, `RETURN`, FC in `RTL`; abort latency <= `abort_latency_max_ms` |
  | S6 | Target maneuver, standoff trial | Kite that reverses direction, plus a crossing distractor: lock retention >= `lock_retention_min`; zero retargets |

  The scripted human approves through the command path (UI command packets),
  waiting at least `approve_settle_ms` after the candidate appears.
- **[S7] Gate and probe seeds.** Before the first gate run, each scenario's
  gate seeds are fixed by rule: seed_i = the first 4 bytes, big-endian, of
  `sha256("E1-gate:<scenario>:<i>")`, for i < `gate_seed_count` (20 for S2, 3
  for the others). Probe seeds use the namespace `E1-probe`. Development,
  debugging, and any tuning use probe seeds only. Each scorecard names its
  seed set (`gate` or `probe`).
- **[S8] Metric definitions.** All times are recording `t_rx` (SITL clock).
  - Abort latency: from the accepted abort's `command` record to the first FC
    frame that confirms RTL (`COMMAND_ACK` accepted for the RTL request, or a
    `HEARTBEAT` in RTL).
  - Attribution: an engaged-track packet is attributed to the truth object
    whose projected center lies inside its box (`u +- w/2`, `v_px +- h/2`);
    the nearest if several; "none" if no object.
  - Retarget: an engaged-track packet attributed to a truth object other than
    the one attributed at the latest T07; "none" never counts; counted once
    per switch.
  - Lock retention: over detection frames from the first T07 to the first of
    `commit`, `COMPLETE`, `RETURN`, `ABORT`, `LAND`, and only frames where the
    target is inside the camera's field of view: the fraction where the state
    is `ENGAGED` or `COASTING` and the engaged packet is attributed to the
    target.
  - Hold error: true distance from the vehicle to the standoff point over the
    [G7] hold window.
  - Commit-plane miss: the plane through the target at the vehicle's closest
    approach, normal to the terminal velocity; miss is the distance from the
    target center to where the vehicle crosses it. One value per S2 run; p95
    over the S2 gate seeds.
- **Scorecard JSON per run:** scenario, seed and seed set, backend and
  versions, law, the [S8] metrics that apply, safety floors, final state,
  transition list, [R3] replay result, pass/fail per check.
- **Safety floors:** no geofence breach (true horizontal distance from home
  <= `geofence_radius_m`); true altitude >= `alt_floor_m` while in `SEARCH`
  through `LOST` (`A` minus `LAUNCH`); no sent setpoint faster than `v_max`.

### 8.1 Probe scenarios, wind, bad frames, airframe (2026-11-20)

These clauses implement §11.1 decisions V-F3, V-D15, V-D16 and V-F2. They
add probe scenarios beside the gate. They change no gate row above, no [S7]
gate seed, no §9 number, and no guidance or tracker clause. Every number in
a probe world is Provisional.

- **[S9] Probe scenarios (V-F3).** The scenarios below are not gate scenes.
  They have no gate seeds. Their probe seeds are seed_i = the first 4 bytes,
  big-endian, of `sha256("V-probe:<scenario>:<i>")`. A seed equal to any
  S1-S6 gate seed is refused. A probe run is scored against the table rows
  in its "Scored as" column: the union of those rows' checks, plus the
  safety floors, [R3] replay, and run completion. Its scorecard names those
  rows (`checks_as`) and carries its world. A probe scenario never counts
  toward the gate verdict ([S0], `gate_complete`). Failing probes are
  expected until the guidance and tracking decisions (V-D2 to V-D12) land;
  they are a baseline, not a gate.

  | ID | Probe | Trial | Scored as |
  | --- | --- | --- | --- |
  | P1 | Static balloon 20-60 deg above the vehicle | touch | S2 |
  | P2 | Tethered balloon blown and swaying in the wind (V-D14), SITL wind | touch | S2 |
  | P3 | Kite flying figure-8s in the wind, SITL wind | standoff | S6 |
  | P4 | Thrown paper plane through the yaw scan, engage preauthorized | touch | S2, S6 |
  | P5 | False-box clutter and a persistent circling bird | standoff | S1, S6 |
  | P6 | Detector misses, frame drops, burst drops, latency jitter | touch | S2 |
  | P7 | The cone-tower X airframe (V-F2, V-F6) | touch | S2 |

- **[S10] Wind (V-D15).** A probe world may carry a wind: a steady speed
  and direction plus SITL turbulence. It reaches SITL only through the
  launch defaults file: `SIM_WIND_SPD`, `SIM_WIND_DIR` (where the wind comes
  from, deg true), `SIM_WIND_TURB`, `SIM_WIND_TC`, and `SIM_WIND_T` = 1 (no
  height scaling). The targets that drift in the wind (P2, P3) use the same
  speed and direction. No code path writes a parameter to a running FC
  ([F1]). Gate worlds carry no wind.
- **[S11] Bad frames (V-D16).** The synthetic camera may add, per world:
  clutter boxes that match no truth object; whole-frame drops, random and in
  bursts (a dropped frame produces no detection packet); and latency
  jitter (delivery stays in frame order). A persistent false track is a
  scene object that the detector reports as a target (P5's bird). Every
  feature is off by default. With all of them off, the camera's output is
  identical to E1's, frame by frame. Gate worlds use none. Random dropout
  in a standoff hold still meets E1-F16.
- **[S12] Airframe (V-F2).** A world names the airframe SITL flies: `plus`
  (SITL model `+`, the E1 gate airframe) or `cone_x` (the V-F6 X quad, from
  the JSON frame file `harness/frames/cone_x.json` with `FRAME_TYPE` 1 and
  the operator's hover throttle and 6S battery limits in the defaults file).
  Gate scenes S1-S6 fly `plus`. The frame file's numbers and sources are in
  its README; all are Provisional.

## 9. Provisional defaults

From brief §6 unless marked "E1". All Provisional.

| Name | Value | Where |
| --- | --- | --- |
| `trial_type` (form default) | `standoff` (E1: the non-contact trial is the default) | prime |
| `v_max` | 2.5 m/s (touch trials) | prime |
| `d_s` | 5 m | prime |
| `hold_tol_m`, `hold_time_s` | 1.0 m, 10 s | [G7] |
| `alpha`, `beta`, `k` | 0.4, 0.1, 5 | prime |
| tracker M of N, `coast_cap` | 3 of 5, 20 frames | [K2], [P2a] |
| `pass_budget` | 1 | prime |
| `search_yaw_rate` | 45 deg/s | [G10] |
| `reacquire_window_ms` | 10000 | T15, T17 |
| attitude rate, `attitude_bound_ms`, `setpoint_hz` | 50 Hz, 100 ms, 10 Hz | [F2], [F3], [G11] |
| `search_alt` | 10 m (E1) | prime |
| `target_width_m` | 1.0 m (E1) | prime |
| `engage_preauthorized` | false (E1) | prime |
| `flight_time_cap_s`, `battery_floor_pct`, `geofence_radius_m` | 180 s, 30 %, 60 m (E1) | prime |
| `v_max_hard` | 5.0 m/s (E1) | prime validation |
| `track_timeout_ms` | 500 (E1) | [P2a] |
| `fc_link_bound_ms` | 1000 (E1) | [P4] |
| `ground_link_timeout_ms` | 5000 (E1) | [U4], [U6]: display only (B-D7); T18 does not read it |
| `takeoff_done_frac` | 0.9 (E1) | T04 |
| `approve_settle_ms` | 1000 (E1) | [M8] |
| `exit_retry_ms` | 1000 (E1) | [M10], [M12] |
| `launch_arm_window_ms` | 15000 (B-D11) | [M12] |
| `tick_hz` | 20 (E1) | [R3], [G11] |
| camera mount (V-D1) | `c3_forward` (E1; the E1 gate and probes P1-P7) or `cone_up` (E2-D2; E2b and the E2 gate). Both nominal, not measured (E1-F9) | [C3] |
| camera lens `f`, `cx`, `cy` (V-D1) | `e1_f1000`: 1000 px, 959.5, 599.5 (E1 placeholder). `hfov100`: 806 px, 959.5, 599.5 (100 deg HFOV, `960 / tan(50 deg)` = 805.5; half-angles 50.0 deg along u, 36.7 deg along v; V-F1, E2-D2). Both uncalibrated (E1-F3) | [G1] |
| lens distortion `(k1, k2, p1, p2, k3)` (V-D11) | all 0 until calibrated. The E2a-2 closed-loop check uses `k1` = -0.3 as a placeholder | [G1] |
| `w_min_px`, `r_assume`, `r_min`, `r_max` | 4 px, 15 m, 1 m, 60 m (E1) | [G2] |
| `tau_max_s`, `tau_edge_margin_px` | 4.0 s, 8 px (E2a-5, V-D9) | [G2a] |
| `tau_vc_min`, `tau_ratio_max` | 0.5 m/s, 2.0 (E2a-5, V-D9) | [G2a] |
| `Kp`, `deadband_m`, `a_max` | 0.8 1/s, 0.25 m, 2.0 m/s^2 (E1) | [G3] |
| `margin_m`, `nose_clearance_m` | 0.05 m, 0.3 m (E1) | [G3] |
| `K_yaw`, `yaw_rate_max` | 1.5 1/s, 90 deg/s (E1) | [G3] |
| `K_alt`, `v_alt_max` | 0.5 1/s, 1.0 m/s (E1) | [G10] |
| `t_overrun_s`, `t_brake_s`, `v_climb`, `t_climb_s` | 0.5 s, 1.0 s, 1.5 m/s, 2.0 s (E1) | [G5] |
| `v_xy_hard`, `v_z_hard`, `yaw_rate_hard` | 5.0 m/s, 2.0 m/s, 90 deg/s (E1) | [F6] |
| `approve_channel`, `approve_pwm_high` | RC 8, 1700 us (E1) | [F7] |
| `approve_pwm_valid_min`, `approve_pwm_valid_max` | 800 us, 2200 us (E1) | [F7] |
| `mission_publish_hz` | 5 Hz on ticks, plus one packet after each input that changes state (E1) | [P3] |
| UDP ports | detection 14601, track 14602, mission_state 14603, fc_link_health 14604, command 14605 (E1) | [C8], [C10] |
| `miss_p95_max_m` | 0.5 m (E1, declared before the first run) | S2 |
| `abort_latency_max_ms` | 500 (E1, declared before the first run) | S5 |
| `lock_retention_min` | 0.95 (E1, declared before the first run) | S6 |
| `alt_floor_m` | 2.0 m (E1) | safety floor |
| `gate_seed_count` | 20 for S2, 3 otherwise (E1) | [S7] |
| `gate_repeats` | 2 (E1) | [S0] |

Tone table (E1, [F8], [M12]): `ACQUIRING`, `ENGAGED`, `TOUCH`, `LOST`,
`RETURN`, `ABORT` each have a distinct short tune; other states have none.

## 10. Done when (tests)

| Series | Clauses | Content | Tier |
| --- | --- | --- | --- |
| P | [C5]-[C9], [P1]-[P5] | Golden packet fixtures beside the tests; byte-exact canonical encoding; decode/encode round-trip; unknown-field tolerance; version, type, range, and undecodable-input rejection through one error type | fast |
| R | [R1]-[R4] | Recording round-trip; token never recorded; replay of a recorded stream reproduces mission states, acks (except `rejected_malformed`), and setpoints, and, when the tracker runs in the core, the track records (E2-D5), with `dw` or, for a recording made before V-D9, without it; miss vector recomputed offline | fast |
| M | [M1]-[M12], T01-T24 | Every transition and every command rejection; precedence; lock stickiness against a higher-scoring track; approve settle; edge-gated launch; exit retries; arm requests in `LAUNCH` (B-D11) | fast |
| K | [K1]-[K4], [P2a], [P2b] | Provisional tracker: M-of-N confirm, coast cap and final packet, id uniqueness across restarts; world angles (V-D10): one id through the vehicle's yaw and pitch, a zenith pass, re-centering, degraded frames dropped, the packet's line of sight and pixels; the width rate `dw` (V-D9) | fast |
| G | [G1]-[G12], [G2a] | Synthetic geometry: known offsets give known commands, commit decisions, and miss vectors; time to contact on a synthetic approach at a known closing speed, its clip and growth limits, and the size-range cross-check with a right and a wrong primed `W` (V-D9) | fast |
| F | [F1]-[F11] | Interlock refusal and SITL proof, gate provably blocks sends, setpoint form and limits, staleness via injected clock, radio approve detector; SITL scripted run (arm, takeoff, velocity, land) and injected attitude staleness | fast + slow (SITL) |
| D | [P1], [C1], [C2], B-D2 | percepd v1 (`test_d_percepd.py`): letterbox and its inverse, decode per output layout, NMS, class filter, flight-grid mapping, packets through the frozen decoder, keep-latest gaps, source and send failures. One optional test runs a real model when a file is given | fast |
| U | [U1]-[U7] | Headless: command idempotency, invalid-state rejection, four commands only, render from a recorded stream | fast |
| S | [S0]-[S8] | Closed-loop SITL scenarios under gate seeds, `gate_repeats` times, [R3] per run, scorecard emitted | slow (SITL) |
| S (probe) | [S9]-[S12] | Probe worlds and seeds, wind and airframe through the defaults file, bad frames (gate camera output unchanged), probe scoring; the cone frame hovers and the wind pushes, on SITL | fast + slow (SITL) |

Tracker clauses (Provisional reimplementation, brief §2 spec):

- **[K1]** Per-axis 2-state Kalman filter `[pos, vel]`, constant velocity, on
  the box center and on the size w, h. The center is filtered in world
  angles (V-D10). The tracker undistorts each box center (V-D11) and
  de-rotates it with the attitude at the frame's `t_cap` ([G1]) before it
  filters it, so the vehicle's own rotation is not in a track. It does not
  filter azimuth and elevation (azimuth is singular at the zenith, where the
  `cone_up` view is centered). Each track keeps a reference direction `d0`
  (its first line of sight) and two axes `e1`, `e2` across it, all fixed in
  NED. The two center filters run on the gnomonic coordinates of the line of
  sight in that tangent plane: `x = f (los . e1) / (los . d0)`,
  `y = f (los . e2) / (los . d0)`, with `f` the lens `f` in px, so one unit
  is one pixel at the image center. When the filtered direction is more than
  `recenter_deg` (5 deg, Provisional) from `d0`, `d0` moves to it; the line
  of sight and its rate do not change. The size filters run on the raw pixel
  width and height. The width filter's rate state is published as `dw`
  ([P2c], V-D9). A box whose center has no finite ray ([G1]) is ignored.
  An attitude-degraded detection frame ([G1]: no attitude sample within
  `attitude_bound_ms` of its `t_cap`) is dropped whole: it gives no packet,
  changes no track, and is counted. A frame that rests on a held sample
  that is too old is dropped the same way (E2a4-D1). A frame whose `t_cap`
  lies between two `ATTITUDE` samples is used, whatever their spacing
  ([G1]). A frame newer than the newest sample the companion holds when the
  frame arrives is used only if that sample is at most
  `attitude_hold_max_ms` (30 ms, Provisional; tracker config, [R2]) older
  than `t_cap`. Otherwise it is dropped whole and counted, apart from the
  attitude-degraded count. The next good frame predicts over the
  real time gap, and `track_timeout_ms` [P2a] bounds the gap for the
  mission. So without `ATTITUDE` from the FC there are no tracks.
- **[K2]** IoU association in the track's tangent plane (V-D10): the track's
  predicted box and each detection box are compared with their centers at
  their [K1] tangent-plane points and their pixel sizes as the extents. A
  track confirms after M hits in its first N frames.
- **[K3]** A confirmed track coasts on a miss and dies per [P2a].
- **[K4]** `track_id` uniqueness per [P2]: ids start from a base derived from
  the tracker's start time on the board clock.

## 11. Findings and decisions log

| ID | Item | Label |
| --- | --- | --- |
| E1-D1 | JSON wire v1 frozen (§2), per brief 3.7, 2026-10-08 | Chosen |
| E1-D2 | Deferred with triggers: binary packets (measured serialization cost), Mahalanobis association (recorded IoU failure in replay; an S6 retarget by id swap is such evidence), IMM (recorded CV-model failure on a real maneuver) | Deferred |
| E1-D3 | Standoff point level with the target ([G3]), and the touch-trial standoff `s_touch`. Reason: brief §6 defaults make a 5 m standoff incompatible with the commit gate whenever `f*W < alpha*1920*d_s` (3840 px*m; for W = 1 m, any lens wider than about 28 deg HFOV), and a pursuit along a fixed line of sight never centers a target above the horizon vertically. Needs Samuel's ratification | Provisional |
| E1-D4 | T03 is edge-gated: a UI prime never launches by itself; the pilot moves the switch into GUIDED after priming (brief 3.10 hazard, 3.11 engage gate) | Chosen |
| E1-D5 | `cmd_id` unique per mission process across senders, fingerprinted retries, `rejected_duplicate_id` (a reloaded page can no longer reuse an id and have an abort swallowed) | Chosen |
| E1-D6 | Exit requests repeat while GUIDED ([M10]); zero setpoints in exit states while GUIDED ([G10]) | Chosen |
| E1-D7 | fc_link two-part interlock: loopback plus SITL proof ([F1]) | Chosen |
| E1-D8 | Time model: input stamps, one transition per input, ticks as the only timed source ([M2], [M4], [R3]) | Chosen |
| E1-D9 | Setpoint `type_mask` 1479 with an explicit yaw rate always ([F6], [G10]) | Chosen |
| E1-D10 | SEARCH holds the primed search altitude ([G10], brief §6) | Chosen |
| E1-D11 | Robustness from the implementation bug hunt: JSON nesting capped at 32 ([C5]) and integers at +-(2^53 - 1) ([C6]), so every accepted packet re-parses from a recording and every derived event name fits 128 chars; more than 64 pending events force a publish ([C9]); a non-finite packet geometry is a degraded packet ([G1a]); one bad input never ends the companion loop (logged and counted) | Chosen |
| E1-F1 | Box origin (top-left vs center) and `t_cap` source of the deployed percepd v0 are unverified. Check against a v0 capture on the Cubie before percepd v1; percepd v1 converts at its encoder if needed | Finding |
| E1-F2 | percepd v0 and tracker v0 emit no `v` field; their packets are not v1 packets. percepd v1 adds it (brief work item 7) | Finding |
| E1-F3 | AR0234 lens intrinsics are uncalibrated; `f`, `cx`, `cy` are placeholders. Boresight calibration from logged miss vectors is an open question (working doc §15) | Finding |
| E1-F4 | The final track packet is not self-identifying; death detection depends on `coast_cap` being shared. Remedy if a mismatch shows up: an additive `final: bool` track field (Samuel decides; it extends the brief §4 field list) | Finding |
| E1-F5 | The approve race is narrowed by `approve_settle_ms`, not closed: the wire cannot name the approved candidate. Remedy: an additive `params.track_id` on `approve_engage` (Samuel decides; it extends the brief §4 field list). Closed 2026-11-24 by E1-D12 (§11.3) | Finding |
| E1-F6 | A companion-process restart while airborne leaves the mission unprimed: prime is refused (not on the ground), the Wi-Fi abort is `rejected_state`, companion budgets and failsafes are off, and guidance sends nothing. The radio hard abort and the FC failsafes are the exits. Not built for in E1 | Finding |
| E1-F7 | An RTL refused while GUIDED gives a zero-velocity hover with RTL requested every `exit_retry_ms`; the pilot takes over by radio. No escalation in E1 | Finding |
| E1-F8 | Attitude receive time includes serial and scheduling latency; v1 does not model it or map `time_boot_ms` | Finding |
| E1-F9 | Camera mount roll and uptilt are assumed zero ([C3]); verify on the airframe | Finding |
| E1-F10 | Live detection recording needs percepd to also send detections to the companion; percepd v0 and tracker v0 likely do not. Deferred to percepd v1 (work item 7). The harness records detections in process | Finding |
| E1-F11 | `LAUNCH` has no own timeout; a refused arm leaves it in `LAUNCH` until the flight-time budget. The part "the mission asks for the arm one time" is closed 2026-11-29 by B-D11 (§11.4): the mission asks again for `launch_arm_window_ms`. `LAUNCH` still has no own timeout (B-F60) | Finding |
| E1-F12 | The commit gate can stay shut at the touch hold point (fill unreachable for the primed `W` and lens, a clipped box, persistent offset); the vehicle then holds until `mark_complete`, abort, or budget | Finding |
| E1-F13 | The candidate choice among several confirmed tracks depends on the tracker's emission order | Finding |
| E1-F14 | The UI token travels in clear over the Cubie Wi-Fi AP; acceptable for controlled demos only | Finding |
| E1-F15 | The [S8] floor "no sent setpoint faster than `v_max`" conflicts with [G5] (climb at `v_climb` = 1.5 m/s) and [G10] (altitude hold up to `v_alt_max` = 1.0 m/s) when a trial is primed below those speeds. The E1 gate primes 2.5 m/s, so it does not trigger. Options for Samuel: cap climb and altitude hold at `v_max`; reject such primes; or scope the floor to closure (horizontal) speed, as brief 3.4 caps closure speed. Not changed in E1. Closed 2026-11-24 by E1-D13 (§11.3) | Finding |
| E1-F16 | [G7] restarts the hold on any coasting packet, so a 10 s hold at 60 fps needs about 600 consecutive hits. With 2 % random detection dropout that is about (0.98)^600, 5.5e-6: S1 cannot pass. The E1 gate world therefore has no random dropout (declared before the first run); dropout is scripted in S3 only. Options for Samuel: let the hold tolerate coasting up to a count, or judge it on elapsed time inside tolerance. Closed 2026-11-24 by E1-D14 (§11.3) | Finding |
| E1-F17 | `GET /state` needs no token, yet each poll is a ground heartbeat ([U6]). Any device on the AP that polls keeps the T18 ground-link failsafe from firing. Remedy if wanted: count only token-bearing polls (a [U6] change). Closed 2026-11-24 by E1-D15 (§11.3) | Finding |
| E1-F18 | The core writes `ground_hb` records only for UI polls. An authenticated ground command is a heartbeat inside the mission but leaves no `ground_hb` record (its `command` record drives replay, so [R3] holds). A reader of `ground_hb` alone sees false gaps | Finding |
| E1-F19 | [R3] replay models one SITL proof per recording. A live FC-link close and reconnect (companiond's reconnect path) resets the proof, so the setpoint comparison would diverge. The harness keeps the link open through a relay. Remedy: link connect/disconnect markers in §3 (a decision) | Finding |
| E1-F20 | In the live companion a `mavlink` tx record is stamped when it is written, not with the causing input's stamp ([R2]). The two differ by processing time; in the harness they are equal | Finding |
| E1-F21 | S4's blackout drops bytes both ways with the link open and starts at the commit stamp, so no terminal setpoint is sent. The riskier variant (blackout one setpoint after commit: ArduCopter keeps the last setpoint until `GUID_TIMEOUT`, 3 s, about 7.5 m at 2.5 m/s) is not tested | Finding |
| E1-F22 | `SIM_STATE` (108) has no time field; the harness stamps each sample with the `time_boot_ms` of the `ATTITUDE` sent just before it (strict alternation verified on ArduCopter 4.7.0). In 4.7.0 its float lat/lon fields carry degE7 values; only `lat_int`/`lon_int` are used | Finding |
| E1-F23 | Brief 3.11 names the switch positions MANUAL / GUIDED / RTL; ArduCopter has no MANUAL mode. The SITL harness uses STABILIZE for that position. Closed 2026-11-24 by E1-D16 (§11.3) | Finding |
| E1-F24 | The [F7] radio approve path is covered by fast tests only; the closed-loop human approves through UI command packets (§8) | Finding |
| E1-F25 | `POST /command` does not require a JSON content type, so a page in the operator's browser can post cross-site. The token still gates execution; unauthenticated posts are acked `rejected_auth` and logged | Finding |
| E1-F26 | Radio approves are stamped at their RC sample, so each live driver must stamp its next core input no earlier than the frames fc_link already ingested (companiond, the UI, and the harness do) | Finding |

### 11.1 Vetting review decisions (2026-11-20)

Samuel reviewed the merged E1 stack with Claude on 2026-11-20 and made the
decisions below. They authorize clause changes in the next phase. The
clauses above stay as written until the PR that implements a decision edits
them and cites its `V-` ID. Inside wire v1 every packet change is additive
([C7], §2). Numbers here are Provisional; none is Measured. [F1] (SITL
only, no parameter writes from fc_link) still holds until a phase brief
lifts it.

| ID | Item | Label |
| --- | --- | --- |
| V-F1 | Airframe correction. The vehicle is an X quadrotor with a tall cone tower above the props that holds the battery and electronics, so it is top-heavy. The camera sits at the tip of the nose. At hover the nose points up, along the thrust axis. [C3] (camera Z on body x, no uptilt), the `camera_sim` mount, and the July CAD sheet's forward-camera quad do not describe this vehicle. Lens: 100 deg HFOV, so `f` is about 806 px on 1920 px (half-angles about 50 deg wide and 36.7 deg short). It replaces the 1000 px placeholder and is still uncalibrated (E1-F3) | Finding |
| V-D1 | The camera mount becomes a configured rotation `R_body_cam`, measured on the airframe, instead of the fixed matrix in [C3]. Guidance and tracking read it from config. The mount angle itself is open (V-F5) | Chosen |
| V-D2 | The touch-trial closing pass uses proportional navigation (PN) sent as acceleration setpoints. ArduCopter adds gravity to an acceleration setpoint, which gives the gravity feedforward. Changes [G5] and [F6] (a `type_mask` that uses acceleration). Pure pursuit [G3] stays for reaching the hold point and for standoff trials | Chosen |
| V-D3 | The approach may climb into a target above the vehicle, which suits the cone airframe. The touch-trial hold point no longer has to be level with the target. This supersedes E1-D3 for touch trials; E1-D3 stays Provisional for standoff trials. The implementing PR sets the hold-point geometry | Chosen |
| V-D4 | Touch hold distance about 2 m, a prime parameter. Consequence: with `f` = 806 px and `W` = 1 m the box is 403 px (0.21 of the frame) at 2 m, so the [G4] fill clause cannot hold at the §9 `alpha` of 0.4. `alpha` drops to about 0.18-0.2, or the commit gate changes, in the implementing PR | Chosen (number Provisional) |
| V-D5 | During the pass, guidance steers until the box touches the frame edge, the tracker loses the target, or time to contact falls below about 0.2 s (V-D9). Then it holds the last command and steers no more. For a 1 m balloon with the 100 deg lens this happens at about 0.4-0.6 m. This replaces the open-loop flight from the commit point in [G5]; brake, climb and `pass_done` stay | Chosen (numbers Provisional) |
| V-D6 | Setpoints run at 50 Hz during the pass (today 10 Hz, §9 `setpoint_hz`). Changes [G11] and §9 | Chosen (number Provisional) |
| V-D7 | FC parameter changes are allowed (for example `ANGLE_MAX`, acceleration setpoint support), in the next phase. The operator sets them; fc_link keeps no parameter-write path ([F1]) | Chosen |
| V-D8 | MPC guidance. Trigger: a recorded scenario or flight where PN fails | Deferred |
| V-D9 | Time to contact `tau = w / (dw/dt)` from the tracker's smoothed width and width rate. It needs neither `f` nor `W`. Uses: hand-off timing (V-D5), a cross-check of size range [G2] (a mismatch means the primed `W` is wrong and is logged), and a second closing-speed source for PN. It needs an additive width-rate field on the track packet [P2]; the implementing PR names it. Valid only while closing, and not once the box clips the frame edge | Chosen |
| V-D10 | Track in world angles. Each box center is de-rotated with the attitude at capture time ([G1]) before the tracker filters it, so the vehicle's own rotation does not break association and PN gets the line-of-sight rate directly. Changes [K1] and the tracker input. Wire changes stay additive | Chosen |
| V-D11 | Lens calibration includes distortion. Box centers are undistorted before use, and `camera_sim` gets the same distortion model. The ChArUco calibration itself happens later | Chosen |
| V-D12 | A detection dropout during the pass holds the last command for up to `coast_cap`. If the track dies, the pass ends: brake, climb, `MISS`. Changes [G10] for `COASTING` inside the pass | Chosen |
| V-D13 | Abort stays RTL for both the Wi-Fi abort and the radio switch. No change | Chosen |
| V-D14 | A target may be tethered (a string to the ground). Accepted risk: the string can wrap a prop, which loses the balloon or crashes the vehicle. Fly over soft ground with no people near, and keep the string off the approach side | Chosen |
| V-D15 | The SITL harness gets wind and gusts (SITL wind parameters) in new scenarios. Gate scenes S1-S6 and their seeds [S7] do not change | Chosen |
| V-D16 | `camera_sim` gets bad frames: false boxes, dropped frames, latency jitter, in new scenarios. Gate scenes do not change. Random dropout in a standoff hold still meets E1-F16 | Chosen |
| V-F2 | SITL flies model `+` (a plus frame). The vehicle is an X with a top-heavy tower. ArduPilot SITL takes a JSON frame file (`--model quad:<file>.json`: mass, diagonal, inertia, motor positions, drag), so the cone can be modeled. The numbers (all-up mass, tower height, battery position, motor diagonal) are open: from CAD or estimated, labeled Provisional | Finding |
| V-F3 | Sim coverage gaps: every touch run uses a static balloon; `ThrownPlane` exists but no scenario uses it; the only false box is S6's scripted bird; targets sit 2-18 deg above the horizon (the old level-approach geometry); the camera model has no distortion and the old mount. New scenarios cover these; gate scenes stay | Finding |
| V-F4 | No YOLO model exists yet, and the percepd v0 source is still missing (E1-F1, E1-F2). Detector-in-the-loop sim waits for a model. A 3D renderer can make labeled training images | Finding |
| V-F6 | Airframe numbers from the Onshape assembly `Skyweave-000-ASM` (2026-11-20). CAD mass 0.527 kg (1.162 lb); Samuel estimates the real vehicle at CAD + 0.25 lb or a little more, so about 0.64 kg. Inertia about the center of mass from CAD: Ixx 2.24e-3, Iyy 2.22e-3, Izz 1.99e-3 kg m^2 (about 2.71e-3, 2.69e-3, 2.41e-3 scaled to 0.64 kg, assuming the added mass spreads like the rest). X frame: motor-to-motor diagonal about 210 mm (side 149 mm). Overall about 256 x 257 mm at the prop tips, 221 mm tall. The battery stands upright in the tower above the props, the nose electronics and camera sit on top, and the FC/ESC stack and feet sit below the props. The center of mass is about 19 mm above the prop plane and about 11 mm sideways from the motor center in CAD (check this on the vehicle). Motors T-Motor Velox V2207 1750KV (the CAD uses a stand-in motor model); props Gemfan Hurricane 51433 (5.1 in diameter, 3.3 in pitch, tri-blade; an `R` on the hub marks the reverse-rotation props; the CAD model shows a 51466); battery 6S 1300 mAh. Thrust is not measured (a thrust stand comes later): T-Motor lists about 740 g at 60 % throttle with a 5.1 in prop, and full throttle is likely 1.3-1.6 kg per motor, so thrust-to-weight is about 8-10 and hover throttle about 0.2. ArduCopter's hover-throttle learning gives a measured hover throttle from the first hover flight. The mesh measurements are from the STL export (inches). These numbers feed the SITL frame file (V-F2) and the 3D model. None is Measured | Provisional |
| V-F5 | Open for Samuel: camera tilt (proposal: about 30 deg forward of the nose axis, wide axis along pitch; Samuel is weighing a yaw rotation of the wide axis between scan and pursuit); lens 100 deg vs 80-90 deg; the 3D sim design (proposal: render-only, with SITL keeping the physics); E1-F5, E1-F15, E1-F16, E1-F17 and E1-F23 stay open | Finding |

### 11.2 E2 planning decisions (2026-11-21)

Samuel worked through the blockers to phase E2 with Claude on 2026-11-21 and
made the decisions below. `PHASE_E2_BRIEF.md` builds on them. As in §11.1,
they authorize clause changes; the clauses above stay as written until the PR
that implements a decision edits them and cites its ID. Numbers are
Provisional; none is Measured. [F1] still holds.

| ID | Item | Label |
| --- | --- | --- |
| E2-D1 | Gate policy for E2. E2 gets its own gate, frozen before any E2b tuning: the cone frame ([S12] `cone_x`), the E2-D2 mount and lens, touch trials only, seeds `sha256("E2-gate:<scene>:<i>")`. Its pass numbers are declared before its first run. The E1 gate (S1-S6, [S7] seeds) does not change and stays green on every E2 PR as a regression check. The configured mount (V-D1) lets it keep the [C3] forward camera | Chosen |
| E2-D2 | Camera mount and lens for now (part of V-F5). The optical axis lies along the nose, which is the thrust axis, so the camera looks straight up at hover. The wide image axis (u) lies along body x: `R_body_cam = [[1,0,0],[0,-1,0],[0,0,-1]]` (mount name `cone_up`). Lens 100 deg HFOV, `f` about 806 px on 1920 px (V-F1), half-angles 50.0 deg along u and 36.7 deg along v. The 30 deg tilt proposal and the yaw rotation between scan and pursuit are set aside, not rejected. Samuel confirmed the wide axis along body x (fore-aft) on 2026-11-21 | Chosen (numbers Provisional) |
| E2-D3 | E2 runs in two parts. E2a: camera and tracker geometry (V-D1, V-D9, V-D10, V-D11, E2-D5). E2b: the PN pass (V-D2 to V-D6, V-D12) and the E2 gate. PN needs E2a's world line-of-sight rate | Chosen |
| E2-D4 | The `v_max` safety floor ([S8], E1-F15) is ignored in E2 for now. The E2 gate does not check it; its scorecards report peak commanded and peak true speed. The E1 gate keeps the floor. E1-F15 stays open. The [F6] hard limits still apply to every sent setpoint | Chosen |
| E2-D5 | The tracker runs inside the companion process, so de-rotation (V-D10) has the companion's attitude history at hand. Detection packets go to the companion. The companion publishes track packets on the track port for external listeners, as it publishes mission_state. No new packet type. Changes [C10] | Chosen |
| E2-D6 | Search from below. With E2-D2 a level vehicle sees only targets at least 40 deg above its horizon (the u half-angle); the yaw scan sweeps that edge around. With a height gap `dh` below the target, the target is visible within about `1.19 * dh` horizontally. The operator flies the search below the balloon. E2 probes and the E2 gate put targets 40-80 deg above the vehicle at search | Chosen |
| E2-D7 | Standoff trials are out of E2. A standoff hold on a balloon is not practical for now; E2 focuses on intercept (touch trials). Kites and thrown planes are out of E2 too. Standoff code stays, and S1, S3 and S6 keep running in the E1 gate. E1-D3 (standoff geometry) and E1-F16 (the hold under dropout) stay open | Chosen |
| E2-F1 | ArduCopter 4.7.0 acceleration setpoints, from a read of the source at tag Copter-4.7.0 (not yet run). `SET_POSITION_TARGET_LOCAL_NED` masks: acceleration plus yaw rate is 1087; velocity plus acceleration plus yaw rate is 1031. The force bit (512) must stay clear: with acceleration used, the handler then holds position instead. The acceleration is kinematic: ArduCopter adds gravity and turns it into lean and thrust, as V-D2 assumes. `GUID_TIMEOUT` defaults to 3 s; on timeout the velocity and acceleration targets go to zero. The position controller jerk-limits the acceleration input (`PSC_JERK_NE`), which adds lag. Acceleration-only mode skips the controller's speed limiting; velocity plus acceleration keeps it. The handler applies each message at once, with no rate limit. E2b proves each point on SITL before PN relies on it | Finding |

### 11.3 E1 leftover decisions (2026-11-24)

Samuel closed five open E1 findings with Claude on 2026-11-24, taking the
recommendation for each. The PR that records these decisions also edits the
clauses and the code. Gate scenes S1-S6 and their seeds do not change.
Numbers are Provisional; none is Measured. [F1] still holds.

| ID | Item | Label |
| --- | --- | --- |
| E1-D12 | Closes E1-F5. `approve_engage` may carry `params.track_id`. The mission accepts it only when that id is the current candidate; a different id is `rejected_state`. The UI page always sends the id of the candidate it displays, and sends no approve when it displays none. The radio approve carries no id and works as before. Additive in wire v1. Changes [P5], [M5], [M8]; adds [U7] | Chosen |
| E1-D13 | Closes E1-F15. The trial `v_max` caps every velocity command in every direction: the altitude hold and the terminal climb obey it too. Adds [G12]; changes [G5], [G10]. The E1 gate primes 2.5 m/s, above `v_climb` and `v_alt_max`, so its commands do not change. E2-D4 still governs the E2 gate | Chosen |
| E1-D14 | Closes E1-F16. The standoff hold clock keeps running through a short dropout (the track coasting, up to `coast_cap`). It restarts only when the vehicle leaves the tolerance, attitude is degraded, or the track is lost. `hold_complete` is still emitted only on a real (non-coasting) packet. Changes [G7]. Standoff trials stay out of E2 (E2-D7); this makes them testable with bad frames (V-D16) | Chosen |
| E1-D15 | Closes E1-F17. Only a state poll that carries the right token is a ground heartbeat. Another device on the access point can still read the status page, but it no longer holds off the T18 ground-link failsafe. A page reload must not break the ground link (Samuel, 2026-11-27): the page keeps the token in the tab's `sessionStorage`, so a reload of the same tab keeps the heartbeat. Accepted consequence: a closed tab, a new tab or a browser restart stops the heartbeat until the operator types the token again, and T18 then sends the vehicle to `RETURN` after `ground_link_timeout_ms`. The token now also travels in clear on each poll (E1-F14 already accepts clear text for controlled demos). Changes [U3], [U6] | Chosen |
| E1-D16 | Closes E1-F23. The switch position that brief 3.11 calls MANUAL is `ALT_HOLD` on the vehicle: the FC holds height while the pilot steers, which is the easiest takeover by sight. `STABILIZE` is the fallback if `ALT_HOLD` behaves badly on the first manual flights. The operator sets the flight-mode parameters (V-D7). The SITL harness keeps `STABILIZE` for that position, because the mission asks only whether the mode is `GUIDED`. No code change | Chosen (Provisional until the first manual flights) |
| E1-D17 | Samuel, 2026-11-29 ("yes" to the question "Hash test: set `OPENBLAS_CORETYPE=HASWELL` in the test environment and Docker image?"; takes option (2) of E1-F34): the test environment pins the OpenBLAS kernel with `OPENBLAS_CORETYPE=HASWELL`. With it the [S11] fingerprint test gives `E1_FINGERPRINT` on an x86-64 CPU with AVX-512 too. The pin goes into the SITL Docker image and into the documented environment lines for a run without Docker. A plain `pytest` run gets it too if the PR can show that it takes effect there; otherwise the PR documents the variable. The pin belongs to the test environment only. It does not go into the `skyweave2` package and not onto the vehicle (the Cubie is arm64). [S11], the fingerprint test, `E1_FINGERPRINT`, the synthetic camera and the gate worlds do not change. Not covered, and left as E1-F34 states them: arm64, CPUs without FMA, and the glibc math variant ([R3] across CPUs, E2a4-F10). The PR records them in a finding. Not built when this row was written. Amended 2026-11-29, after the first build and before anything was pushed: the pinned value is `NEHALEM`, not `HASWELL`. Who decided what: Samuel said yes to pinning the kernel, and the question put to him named `HASWELL`. The implementing session chose `NEHALEM` afterwards. Samuel has not been asked about the value, and it is open to his objection. Reason: OpenBLAS does not check a forced kernel against the CPU (E1-F35), so `HASWELL` can end in an illegal instruction where AVX2 or FMA is missing. The case that matters is the linux/amd64 image under Rosetta on the Mac. The `Nehalem` kernel needs no AVX, and it gives the same recorded fingerprint on the machine of E1-F34. Everything else in this row stands | Chosen (the value `NEHALEM` Provisional until Samuel confirms it) |
| E1-F27 | An `approve_engage` whose `params` is not a JSON object is rejected by the decoder (`rejected_malformed`), as for `prime`. Before E1-D12 the field was ignored on an approve. A `track_id` of `null` is a wrong type (`rejected_params`); only an absent key means "no id". No known sender does either | Finding |
| E1-F28 | The page's approve names the candidate displayed at the click. The display follows the companion by up to one poll period (500 ms), so `approve_settle_ms` (1000 ms) must stay above the poll period | Finding |
| E1-F29 | The token-bearing poll rule ([U6]) and the page script are covered by fast tests on the server side only. The page's JavaScript has no executed test in the suite; it was run once against a stub page on 2026-11-27. Check it in a real browser on the bench. `GET /state` also reports whether the poll counted as a heartbeat, and the page shows it | Finding |
| E1-F30 | The token sits in the tab's `sessionStorage` in clear until the tab closes. The page loads no third-party script. Same scope as E1-F14 | Finding |
| E1-F31 | No gate scene has a dropout inside a running hold: in S3 the short dropout falls during the approach. So E1-D14 is covered by fast tests only (one runs the real companion core). A standoff probe with random dropout (V-D16) would cover it on SITL | Finding |
| E1-F32 | [G7] checks tolerance and attitude only at engaged-track packets. While the track coasts, `|q|` is not checked and guidance commands zero velocity ([G10]). The number of coasting stretches in one hold is not bounded. `hold_complete` can come later than start + `hold_time_s`, on the next real packet | Finding |
| E1-F33 | From a read of the code, not measured: with random dropout, each single coasting frame fires T08 then T09 and resets the [G3] limiter to zero. At 2 % dropout and 60 fps that is about 1.2 resets per second, so the approach to a standoff point may be slow. Check before standoff trials run with bad frames | Finding |
| E1-F34 | The [S11] fingerprint depends on the CPU, not only on the code (found 2026-11-28 on the cloud machine: Xeon with AVX-512, glibc 2.39, numpy 2.2.6). There the test gets `9c543d4fe75d1292...`; `E1_FINGERPRINT` is `4adfda96f34dbac5...`. The constant came with PR #3 (cf9fc63) and has not changed since; nothing records the platform that computed it. On this machine the code of E1 (2575116), of cf9fc63 and of 329c369 gives the same hash, so the camera and the gate worlds are unchanged since E1. Cause: numpy's `@` runs in OpenBLAS, which picks a kernel from the CPU at load. With AVX-512 it is `SkylakeX`, which fuses multiply and add in `R.T @ v`; the four older kernels do not. The two `R.T @ p` products in `SyntheticCamera.project` carry this into the hash. Evidence: with `OPENBLAS_CORETYPE` set to `PRESCOTT`, `NEHALEM`, `SANDYBRIDGE` or `HASWELL` the test passes on this machine (fast tier 624 passed with `HASWELL`); with only those two products written as plain sums in a scratch script, the hash is the constant. What differs: truth `u` in 5 of 35 worlds, truth `v` and depth in 2, each by 1 ulp, and box values by at most 2.3e-13 px. Each world's run-log object, `t_deliver_ms`, the target position, the yaw and the camera rotation are the same. Second dependence, not the cause here: glibc picks its `exp` from the CPU. With FMA and AVX2 masked (`GLIBC_TUNABLES`, seen to take effect) 2 of 4200 `exp` results move by 1 ulp and the hash is a third value, `25020dfd7fdb8881...`. Ruled out: the branch, the Python build, the C library version, numpy's random draws, and `sin`, `cos`, `atan2` on this path (all correctly rounded in both glibc variants). Not known: which platform made the constant. Any x86-64 with FMA and without AVX-512 fits; native macOS arm64 was not tested. Gate runs: the worlds are identical on every machine, and the sim camera's boxes move by 2.3e-13 px against 1 px of noise, so gate runs here and on the Mac compare as before (E2a4-F21). [R3]: a recording holds the detection packets, so the camera difference never enters a replay. The 70 recordings of the 2026-11-28 gate replay exactly under the `Haswell` and `Nehalem` kernels. With FMA and AVX2 masked in glibc, 63 of 70 do not: 19937 of 112986 `track` records differ (relative difference up to 8e-10), and every mission state, ack and setpoint still matches. glibc's two variants differ on some `sin`, `cos` and `atan2` inputs of the core, never on `hypot` or `sqrt`. That is E2a4-F10 seen on x86. Options for Samuel, none built: (1) one reference platform for the fingerprint, and a skip with a reason elsewhere; (2) pin the kernel in the run environment (`OPENBLAS_CORETYPE=HASWELL`), which needs no code change and leaves arm64 and CPUs without FMA open; (3) write the two products as plain arithmetic, which keeps the constant but edits the fenced camera, and leaves `exp`; (4) one fingerprint per platform class; (5) hash rounded values, which weakens "identical" in [S11]. For [R3]: accept replay on the recording's platform only, or compare `track` records to a tolerance. Options closed 2026-11-29 by E1-D17 (§11.3): option (2), the kernel pin. The value pinned is `NEHALEM`, not the `HASWELL` that option (2) names (E1-D17 as amended; the reason is in E1-F35). The [R3] question is not decided (E1-F35) | Finding |
| E1-F35 | How E1-D17 is built, why the value is `NEHALEM`, and what the pin does not cover (2026-11-29, on the machine of E1-F34: Xeon with AVX-512, numpy 2.2.6 with its own OpenBLAS 0.3.29). Built: `ENV OPENBLAS_CORETYPE=NEHALEM` in `v2/docker/sitl/Dockerfile`; the environment lines for Linux x86-64 without Docker in `v2/docker/sitl/README.md`; a line in `v2/tests/conftest.py` that sets the variable on x86-64 when the environment does not. The first build on this branch pinned `HASWELL`; the value changed before anything was pushed (E1-D17, amended). The value: OpenBLAS does not check that the CPU can run a kernel it is told to use (read in `driver/others/dynamic.c` of OpenBLAS 0.3.29: the CPU checks are only on the path where OpenBLAS picks the kernel itself). So a forced `Haswell` kernel can stop with an illegal instruction on an x86-64 CPU without AVX2 or FMA. That was not tested: this machine has both. The case that matters is the linux/amd64 image under Rosetta on the Mac: whether Rosetta gives the container AVX2 and FMA was not checked, and with `HASWELL` the conftest line could then stop every pytest run in that container. The `Nehalem` kernel needs no AVX: it is the kernel OpenBLAS itself falls back to when AVX is missing (its own message in the library). That is the reason for the value. Which kernel gives the recorded hash here, each forced from the environment: `PRESCOTT`, `NEHALEM`, `SANDYBRIDGE` and `HASWELL` pass the fingerprint test; `SKYLAKEX` fails. This numpy's OpenBLAS holds these five x86-64 kernels. Plain `pytest`: OpenBLAS reads the variable once, when numpy loads the library. The line does nothing at the top of `tests/drone/conftest.py`, because pytest imports `v2/tests/conftest.py` first and that file loads numpy through `skyweave2.contracts`. Seen with the variable removed from the environment (`OPENBLAS_VERBOSE=2` prints the kernel). Line in the drone conftest (tried with `HASWELL`): kernel `SkylakeX`, and the fingerprint test fails with the `9c543d4f...` hash of E1-F34. Line in `v2/tests/conftest.py`: kernel `Nehalem`, and the test passes. Drone fast tier with the variable removed: 623 passed and that 1 failure without the line; 624 passed, 1 skipped with it. The 45 fast replay and recording tests (`test_r_replay.py`, `test_r_recording.py`) are among them and pass under `Nehalem`. A value in the environment wins. Side effect: a plain run of the non-drone tests on x86-64 now uses the `Nehalem` kernel too. Six of the nine non-drone test folders pass under `Nehalem` and under `SkylakeX` (`contracts`, `geometry`, `eval`, `faults`, `fusion`, `sensor_model`: 196 passed, 3 skipped, each way). `detector`, `edge` and `transport` were not run to the end under both (too slow for this session). The harness is not pytest. It gets the pin from the image or from the environment lines only. Checked here with a scratch script over `build_world`: the 35 gate worlds hash the same under `Nehalem`, `Haswell` and `SkylakeX`, as E1-F34 says. No test was added: the fingerprint test is the check. Not covered by the pin, and left as E1-F34 states them. (1) arm64: the Mac without Docker, and the Cubie. `NEHALEM` is an x86 kernel, and the conftest sets nothing there. The fingerprint on native macOS arm64 is still not tested. (2) CPUs without FMA. glibc picks another `exp` there and the hash is a third value (E1-F34); the pin does not touch glibc. (3) The glibc math variant: [R3] across CPUs (E2a4-F10) stays as E1-F34 states it, and its two options are open. The image with the pin was built and run on this x86-64 machine (2026-11-29): the variable is `NEHALEM` in the container, OpenBLAS reports the Nehalem kernel, and the drone fast tier passes in it (691 passed, 1 skipped, on the branch with `main` of PR #13 merged in). Not verified: the image under Rosetta on the Mac. `run.sh` does not change, so an image built before this change has no pin until `run.sh build` runs again | Finding |
| E1-F36 | Found in passing by the second reviewer of E2a-5, 2026-11-29; the code is older than E2a-5. FC telemetry is ingested without a check of its values ([F2], [M2a]; `VehicleState.ingest`). No clause says what a frame with a good CRC and a bad value does. `rx_bad` counts frames that pymavlink cannot parse; it is a counter in the code and in `run.json`, not a field of [P4]. Reproduction (2026-11-29, fast, the real core with a recorder; a standoff trial in `ENGAGED` on a static balloon 8 m ahead; a clean 50 Hz stream with one bad frame at 5000 ms). The smallest input is one `ATTITUDE` with `yaw` = +inf. What one bad frame does: (a) `ATTITUDE` yaw = inf: the tick at the frame raises `ValueError` in guidance (`azimuth`, `wrap_pi`), so that setpoint step is lost. With the tracker in the core the next 5 detection inputs raise too: the tracker de-rotates with the bad sample and makes track packets that hold NaN, and the recorder's JSON encoder refuses them. Without the tracker the next track input raises in guidance ([G7]). In `SEARCH` nothing raises. (b) yaw = NaN: no tick raises. The setpoint of that step carries a yaw rate of +90 deg/s, the `yaw_rate_max` limit, because the clamp of a NaN returns the limit. It is finite, so [F6] would send it, for one setpoint period (100 ms). With the tracker, 5 detection inputs raise as in (a). roll = NaN: the tracker part only. (c) pitch = inf: the tracker raises on one detection input (`cos` of inf), then 4 more raise as in (a). (d) A finite absurd yaw (1e30): nothing raises; the engaged track coasts for a few frames (T08, T09). (e) `LOCAL_POSITION_NED` x = inf: `budget:geofence` fires, then `RETURN` and RTL. x = NaN: nothing fires, and the geofence check is off until the next frame. vx = NaN or inf: only the [G2a] log reads it, and it skips the packet. (f) `SYS_STATUS` `battery_remaining` = -128: `budget:battery` fires, then `RETURN` and RTL; only -1 means unknown. (g) `HEARTBEAT` with a garbage `custom_mode`: `failsafe:mode`, `ABORT`, `RETURN`. That is T20 as written; a garbage mode cannot be told from a real change. (h) `GLOBAL_POSITION_INT` at the int32 limits, `EXTENDED_SYS_STATE` 255, `RC_CHANNELS` with 255 channels at 65535: no effect in `ENGAGED`. In the live program `companiond._guarded` catches each of these exceptions (tick, detection), logs it and counts it in `input_errors`, and the loop goes on, as E1-D11 says. What is lost: the setpoint of that tick (the FC keeps the last one), the publishing of the packets of each failed input, and up to 5 frames of track packets. In every case the mission was in `ENGAGED` at the end; after (a) the pursuit command fell from 2.4 to 0.2 m/s for a step (a limiter reset). `fc_link.poll` runs outside `_guarded`, but ingest does not raise on any of these values. The harness and `replay` have no guard, so there an exception ends the run. [R3]: the live recording of (a) cannot be replayed (`replay` raises), and that of (b) replays to a track mismatch (the live run recorded no packet after the one the recorder refused; replay has no recorder and makes them). So such a recording can exist, and it does not replay today. None is known: no SITL run has sent a non-finite value. How it can happen: an FC with a sick estimator can send NaN in every frame; the CRC-16 passes one corrupted frame in 65 536, and about 1 in 256 random float32 patterns is not finite. Nothing was changed: no clause covers the case, so the behaviour stays. Proposed rule, for Samuel ([F2], [M2a]): a frame from the FC whose used fields are not valid is not ingested for its content: no attitude sample, no change to a predicate. It still counts for `fc_link_up`, it is still recorded ([F10]), and it is counted. Valid means: every used float is finite; `ATTITUDE` roll and yaw lie within +-pi and pitch within +-pi/2, with a small margin; `battery_remaining` lies in -1..100. The rule belongs in `VehicleState.ingest`, which replay runs too; `rx_bad` lives in fc_link, which replay does not run. With it, a stream of bad `ATTITUDE` frames becomes attitude-degraded by [F3] after `attitude_bound_ms`, and [G8] commands zero velocity. A second point for the same decision: the [G3] yaw clamp should not turn a NaN into the limit. With the rule a recording that holds such a frame would replay, but not to its own record | Finding |

### 11.4 Bench bring-up decisions (2026-11-27)

Samuel's next step is to power the vehicle on the bench: props off, no
power to the motors, no flight. He made the decisions below with Claude on
2026-11-27. They lift the E1 "SITL only" fence for bench work only. Nothing
here lets the companion arm, take off or command a real FC. Numbers are
Provisional; none is Measured.

| ID | Item | Label |
| --- | --- | --- |
| B-D1 | The companion may talk to the real FC on the bench. [F1] gets part (c): with the explicit `real_fc` option, fc_link accepts a serial endpoint and skips the SITL proof, so it can request telemetry, send its heartbeat, play tones and send exit requests. In that mode the setpoint gate cannot be unlocked, so velocity setpoints, arm and takeoff still write zero bytes. Bench rule for the operator: props off and no power to the motors. Unlocking setpoints on a real FC needs a later recorded decision, after manual flights with the companion powered and logging (E1 brief §9) | Chosen |
| B-D2 | percepd v1 is written new (the v0 source is still missing, V-F4). It is a Python process: it reads the camera, runs a detector behind a small backend interface, and sends one [P1] detection packet per processed frame to the companion's detection port, with `t_cap` on the board monotonic clock [C1]. The first backend is ONNX Runtime on the CPU with a COCO-trained YOLO model, for testing that the chain works; a class filter picks which COCO classes become boxes. The NPU backend and the single-class balloon model come later. The CPU backend's speed and latency are not the flight numbers. [P1] does not change | Chosen (Provisional) |
| B-D3 | The repo gets an install script and service files for the Cubie A7S, under `v2/deploy/cubie/`. They install the drone stack, start the companion and percepd at boot, and bind the ground UI to the access-point address. The UI token lives in a root-only environment file on the board and never in the repo | Chosen |
| B-D4 | The repo gets an FC parameter baseline for this airframe, under `v2/deploy/fc/`. The 1251-parameter baseline that the E1 brief names was not found in the repo or in `_local/`, so this file is built new from the ArduPilot documentation and the V-F6 airframe numbers. The operator loads it with a ground station; fc_link still has no parameter-write path ([F1]). Every value is Provisional until bench and flight tests confirm it | Chosen (Provisional) |
| B-D5 | Samuel, 2026-11-28: when the companion (the Cubie program) stops in autonomous flight, the FC does its failsafe action (RTL, V-D13) by itself. The FC parameter baseline turns on the FC ground-station failsafe and makes it watch the companion's `HEARTBEAT` (closes the option in B-F25). The PR that builds it chooses and records the parameters (`FS_GCS_ENABLE`, the timeout, which system ID the FC watches, `FS_OPTIONS`), checks each against the ArduCopter 4.7.0 metadata, and tests on the pinned SITL: heartbeat loss in GUIDED gives RTL; it also records what happens in a pilot mode (ALT_HOLD), with a ground station connected, and before the first heartbeat. No parameter-write path in fc_link ([F1]); the companion code changes only if the test shows a need, and then the PR says why. Every value is Provisional until a flight test | Chosen (Provisional) |
| B-D6 | Samuel, 2026-11-28, design rule for the vehicle: the Cubie has a limited scope and stays out of the hot path as far as possible. It works out where the vehicle must go and does the heavy computation (detector, tracker, guidance). The FC (the MCU) owns the failsafes. The radio link (ExpressLRS, RadioMaster transmitter) is the backbone for control and abort. So a safety function must not depend on the Cubie or on Wi-Fi alone: the FC or the radio must cover it too. B-D5 follows from this rule. Parts of the present design that the rule puts in question, each open until its own decision: (a) T18 sends the vehicle to `RETURN` when the Wi-Fi ground heartbeat stops, with a good radio link; (b) the speed cap [F6] lives only in the Cubie (B-F21: the FC does not limit GUIDED velocity setpoints); (c) T17 battery and geofence checks in the Cubie duplicate the FC battery failsafe and fence; (d) the E2b pass plans 50 Hz setpoints from the Cubie (V-D12); (e) the emergency stop (B-F28). This row changes no clause | Chosen |
| B-D7 | Samuel, 2026-11-28 ("No, radio decides"; follows B-D6, item (a)): a lost Wi-Fi ground heartbeat alone no longer sends the vehicle to `RETURN`. T18 fires on FC link loss only. The Cubie still records each ground heartbeat [R2], and the page still shows the ground link as up or lost (`ground_link_timeout_ms` becomes a display value). Radio loss stays the FC's own failsafe (RTL), which the mission sees as a mode change (T20). The PR edits T18, [M4], [U6] and the §9 row, and cites this ID. The reason name `failsafe:ground_link` stays valid for old recordings and is never produced again. The harness sends ground heartbeats in every gate run, so no gate scene depends on the old rule | Chosen |
| B-D8 | Samuel, 2026-11-28 ("No, radio can approve"): the vehicle may engage with no page connected. The radio approve switch still approves the candidate ([M8], E1-D12), and a trial primed with `engage_preauthorized` still engages by itself. No rule holds an engage back for a lost Wi-Fi ground link. The radio mode switch is the exit (T20). No code change | Chosen |
| B-D9 | Samuel, 2026-11-28 ("Yes longer delay"; closes the option in B-F37): the Cubie service restarts the companion program only after a delay longer than `FS_GCS_TIMEOUT`, so the FC sees the loss and does its failsafe action before a new, unprimed program sends a heartbeat. The PR sets `RestartSec` in `v2/deploy/cubie/skyweave-companion.service` above the timeout with a margin, adds a check that ties the two values together, and measures the heartbeat gap on the pinned SITL with the real program. The gap on the board stays a bench check. Not built when this row was written | Chosen (Provisional) |
| B-D10 | 2026-11-28, the emergency stop moves to the radio arm switch (follows B-D6, item (e); the proposal and its SITL results are in B-F46). The pilot's arm switch on RC channel 5 arms and disarms the vehicle, and it is the emergency stop. Switch low stops the motors in any mode, in the air too. The FC then disarms by itself after half of `DISARM_DELAY` (5 s). Until it has disarmed, switch high starts the motors again. Switch high arms in a pilot mode (ALT_HOLD). In GUIDED the switch does not arm by itself; the FC accepts the Cubie's MAVLink arm ([M12]) only while the switch is high. Baseline lines: `RC5_OPTION 165` (Arm / Emergency Motor Stop), `RC7_OPTION 0`, `DISARM_DELAY 10`. Design rule: B-D6. The radio and the FC own this safety function; the Cubie and Wi-Fi have no part in it. It replaces the motor emergency stop on channel 7 (`RC7_OPTION 31`, brief 3.11, B-F28), which did not disarm and let the motors start again on release. Options 165 and 31 share one stop flag in the FC, so no channel may keep option 31 (B-F46). Lint rules R07 and R08 of `check_params.py` change to match; the old R08 said "no arm switch". No clause of §1 to §10 changes: T03, [M12] and E1-D4 stand, and the transmitter still cannot arm in GUIDED (`GUID_OPTIONS` 0). The PR changes the parameter file, the lint rules and the fc README, and checks the behaviour on the pinned SITL. Every value is Provisional until a bench test with the props off and a flight test. Samuel was told on 2026-11-28 that rule B-D6 points to this setup, and he did not object. He has not said yes. His explicit yes is still needed before the PR that builds this merges. Changed 2026-11-29 by B-D12: the motor stop of this row is now stage 2 of a two-stage stop, and a landing (stage 1) comes before it. The three baseline lines of this row stay | Provisional |
| B-D11 | Samuel, 2026-11-29: yes to the question "Must the mission ask for the arm again in `LAUNCH`, so the arm switch is the last launch step?" (the question comes from the planned radio setup with an arm switch, where a switch that is low refuses the Cubie's arm; follows B-D6: the radio owns the last step and the Cubie only asks). The rule: the mission requests arm and takeoff on entering `LAUNCH`, as before. While it stays in `LAUNCH`, on each tick with the T03 vehicle conditions (link up, mode `GUIDED`, on_ground, disarmed, attitude fresh), it requests them again, at most once per `exit_retry_ms`. That is the [M10] period and the [M10] counting; the machine gets no second retry mechanism. The requests end for the rest of that `LAUNCH` at the first tick that shows the vehicle armed. They end when `launch_arm_window_ms` has passed since the T03 stamp. They end when the mission leaves `LAUNCH` (T04, T17, T18, T19, T20). Each request logs `fc_request:ARM_AND_TAKEOFF`, and the end of the window logs `launch_arm:expired`. The mission does not read the FC's answer to a request; it reads the armed flag, as [M10] reads the mode. Limits. T03 and E1-D4 do not change: the mission enters `LAUNCH` only after the pilot moved the mode switch into GUIDED after the prime. No transition row changes and none is added. `LAUNCH` still has no own timeout (E1-F11): after the window the mission stays in `LAUNCH` and requests no arm, until the flight-time budget (T17), the mode switch (T20) or an abort (T19). A disarm that follows an arm in the same `LAUNCH` is final for that trial: the mission does not request the arm again. The rule does not depend on the arm switch; it also acts on an FC that has none. Samuel said yes to the rule. The window, its value and the "armed ends it" rule are the guards of the PR that builds it (finding B-F61); he has not seen them. New number: `launch_arm_window_ms` = 15000 (Provisional). It is a new limit on the requests, not a state timeout. A recording made before this decision has no such key in `meta.config.mission` and reads as 0: one request on entry, the old rule. The PR edits [M12], [R2], the §4.6 event list, §9 and the §10 M row, and cites this ID | Chosen (numbers Provisional) |
| B-D12 | Samuel, 2026-11-29, his answer on B-D10: "Estop should be just landing ideally with maybe estop again to fall, we need to make sure it's failproof." He also wants to reach the stop quickly. So the emergency stop has two stages. Stage 1: the vehicle lands where it is, from any state. Stage 2: a second, deliberate action stops the motors, and the vehicle falls. Stage 2 is the last resort. This changes B-D10: the motor stop of B-D10 becomes stage 2, and a fall is no longer the first response. Failproof means: no single failure of the Cubie, of Wi-Fi or of the Cubie's software may stop stage 1 or stage 2 from working, and neither stage depends on the Cubie (design rule B-D6: the FC and the radio own safety). The stop must be fast and simple for the pilot to reach. Samuel did not say which physical switches, which switch type, which RC channels or which parameter values (`FS_OPTIONS` is one of them). Those are proposals of the PR that builds this row, and each one is Provisional. The choice of the physical switches is his. The PR defines the FC side by RC channel and says what the transmitter must send. It compares the candidates (two controls in the FC; one control used two times; the sequence made in the transmitter), tests a failure matrix on the pinned SITL, and records the results as B-F65 to B-F74. Lint rules keep their numbers, and new lines get new rules. No clause of §1 to §10 changes. fc_link, the mission, the tracker and the committed harness do not change, and no parameter-write path is added ([F1]). Nothing is Measured. The PR stays unmerged until Samuel says yes. Samuel answered two of the open points the same day, 2026-11-29: "One button pressed twice. Let's keep controller + radio options in code so we can pivot, but for now just Radiomaster pocket only." So the pilot's control is one momentary button: the first press is stage 1 and the second press is stage 2. The transmitter is a RadioMaster Pocket (EdgeTX, ExpressLRS), and only that one for now. The transmitter makes the two presses into two RC channels. The transmitter side is decision B-D13, on branch `claude/radio-pocket-estop`. The FC side of this row does not change with that answer: one RC channel for each stage | Chosen (the two stages); Provisional (every channel and parameter value) |
| B-D13 | Samuel, 2026-11-29, on how the pilot gives the two stages of B-D12: "One button pressed twice. Let's keep controller + radio options in code so we can pivot, but for now just Radiomaster pocket only." So one momentary button gives both stages. Press 1 is stage 1: the vehicle lands. Press 2 is stage 2: the motors stop. The transmitter is the RadioMaster Pocket (EdgeTX, ExpressLRS) only, for now. The transmitter and controller options stay in the repo, under `v2/deploy/radio/`, so that the project can change the transmitter or move the press logic. The press logic lives in the transmitter: it turns the presses into the channel values that the FC side of B-D12 reads (stage 1 on RC channel 7, stage 2 on RC channel 5). The FC stays parameter-only (B-D12): no script and no new code on the FC. The physical arm switch stays a direct path to stage 2 that does not pass through the press logic. Samuel did not say which physical button, which switches, which press timing, which EdgeTX version or which ExpressLRS settings. Those are proposals of the PR that builds this row. Every switch assignment, time and value is Provisional. The choice of the physical controls is his. The PR adds a channel contract for any transmitter, the Pocket model file, a reference model of the press logic with fast tests, and a bench procedure with the props off. It records its facts, choices and open checks as B-F75 to B-F82. The PR does not load the model file on a radio and does not run it in the EdgeTX simulator. No clause of §1 to §10 changes. Nothing is Measured | Chosen (one button, two presses; the Pocket only for now; the options stay in the repo); Provisional (every assignment, time and value) |
| B-F1 | `real_fc` lives in the link config (`vehicle_state.LinkConfig`); `meta.config` carries it as `link.real_fc`. A recording made before B-D1 has no key and reads as false | Finding |
| B-F2 | With `real_fc`, the [F2] stream requests go out when the FC is first heard and again after a link loss. There is no `COMMAND_ACK` check and no retry while the link stays up. The FC forgets the requests on reboot. A lost request shows as link up with stale attitude; restart the companion. Not checked on hardware | Finding |
| B-F3 | With `real_fc`, the companion sends a `HEARTBEAT` at 1 Hz (`ONBOARD_CONTROLLER`) whenever the port is open, also before the FC is heard, and tones the same way. They reach whatever device the operator names. [F1] (c) gives no rate | Chosen (Provisional) |
| B-F4 | The serial transport uses the standard library (termios): raw 8N1, no flow control, a fixed list of rates. The port is not opened exclusively. If the port will not take a whole frame, the link closes and reopens, and a torn frame can reach the FC (dropped by CRC). A pulled wire on a hardware UART is silence, not a hangup: the link reports down after `fc_link_bound_ms`. Tested on a pseudo-terminal only | Finding |
| B-F5 | The ground UI and the health packet [P4] do not show `real_fc`. Only the start log and `meta.config` do | Finding |
| B-F6 | `--real-fc` on a loopback endpoint also skips the SITL proof (the gate stays locked). It allows a rehearsal against SITL; a loopback bridge to a real FC is then writable for tones and exit requests | Finding |
| B-F7 | percepd v1 maps detector edge coordinates to [C2] by subtracting 0.5 px, so the image spans [-0.5, 1919.5] x [-0.5, 1199.5]; boxes are clipped to it. [C2] and [P1] do not state the box-edge convention | Chosen (Provisional) |
| B-F8 | `t_cap` is the board clock when the frame grab returns. Exposure, readout, USB, driver queue and scheduling delays are not measured (E1-F1 stays open). percepd logs the gap to the V4L2 buffer timestamp as a bench aid | Finding |
| B-F9 | The tracker ignores a packet whose `t_cap` is not newer than the last one, so two frames grabbed in the same millisecond lose the second. Not seen in tests | Finding |
| B-F10 | A frame on which the detector fails sends no packet (a `frame_seq` gap). An empty packet would claim "no target" | Chosen (Provisional) |
| B-F11 | COCO stand-in settings: model YOLOX-Tiny (Apache-2.0, not in the repo), classes `sports ball`, `kite`, `frisbee`, best allowed class, confidence 0.25, NMS IoU 0.45, at most 20 boxes. Not tuned on a real balloon. A source that is not 1920 x 1200 is stretched to the flight grid (bench sources only) | Provisional |
| B-F12 | percepd's grab thread converts every 1920 x 1200 YUYV frame to BGR, also frames it then drops. The CPU cost on the A7S is unknown. CPU inference took about 40 ms a frame on an Apple M4 ARM container; that is not the board's number | Finding |
| B-F13 | Not built from E1 brief work item 7: percepd config file, heartbeat, kernel preflight, cue hook, NPU model. The two Ultralytics output decoders are tested on synthetic tensors only | Deferred |
| B-F14 | percepd v1 meets E1-F2 (packets carry `v`) and E1-F10 (the companion records the detections it receives; seen in a two-process run) | Finding |
| B-F15 | The UART device name on the Cubie A7S is not known; the deploy config has a placeholder. The pin logic voltage against the FC pads is unchecked | Finding |
| B-F16 | The board bring-up notes say the kernel that runs the NPU had no driver for the A7S Wi-Fi chip. The access point and the NPU may need different kernels. The CPU backend (B-D2) lets the bench run on a kernel with Wi-Fi. Open for Samuel before flight. Samuel, 2026-11-28: the stock image did not work; the board ran a community Armbian fork, and the NPU clock was raised to just below 1 GHz. That kernel build is not saved (probably deleted). Check on the board which image it runs now and if Wi-Fi works on it | Finding |
| B-F17 | One recording has no size limit while the companion runs; the deploy prunes old recordings only at companion start. A companion start that fails after it opens the recording leaves a small file per retry | Finding |
| B-F18 | The deploy accepts a narrower token alphabet than [P5c]: 8-256 characters of `[A-Za-z0-9._-]`, because the systemd environment file changes quotes and backslashes | Chosen (deploy rule) |
| B-F19 | The board has no real-time clock: journal times and the UTC part of recording names can be wrong. Order comes from the sequence number in the name and from board ms [C1] | Finding |
| B-F20 | ArduCopter 4.7 renamed parameters and changed units (`ANGLE_MAX` is `ATC_ANGLE_MAX` in degrees, `ARMING_CHECK` is `ARMING_SKIPCHK`, `WPNAV_*` is `WP_*` in m/s). V-D7 and E2-F1 use an old name. The baseline uses the 4.7 names, checked against the 4.7.0 metadata and the pinned SITL | Finding |
| B-F21 | In SITL 4.7.0 the `WP_SPD*` limits do not limit GUIDED velocity setpoints (an 8 m/s setpoint reached 8.1 m/s with `WP_SPD` 5; one run). The [F6] limits are the only limit on a commanded velocity | Finding |
| B-F22 | ExpressLRS sends channel 5 as a 2-position arm channel. The baseline puts the mode switch on channel 6, the emergency stop on 7 and approve on 8. The harness uses channel 5; no code depends on it | Finding |
| B-F23 | Board version conflict: the E1 brief says H743-SLIM V4, Samuel says V3. Firmware target `MatekH743` is assumed for both. Check on the bench. Samuel confirmed V4 on 2026-11-28. Still open: the bench check that the `MatekH743` firmware finds the V4 sensors (two IMUs and the barometer) | Finding |
| B-F24 | The battery current scale is unknown for the 4-in-1 ESC, and the voltage scale has two documented values (11.0 and 10.5). Until they are calibrated, the battery percentage and so the T17 battery floor are not trustworthy; the FC voltage failsafes are the backstop | Finding |
| B-F25 | Companion loss in GUIDED: the vehicle stops after `GUID_TIMEOUT` and hovers (E1-F6). The baseline leaves the FC ground-station failsafe off. Option before autonomy: that failsafe on the companion's heartbeat. Open for Samuel. Closed 2026-11-28 by B-D5 (built: B-F32 to B-F39) | Finding |
| B-F26 | The bidirectional-DShot firmware build for this board has no tunes, only a beep (ArduPilot board page). That conflicts with the distinct tones of [F8]. Decide before using RPM telemetry | Finding |
| B-F27 | The FC failsafe action is RTL (V-D13), which needs a proven compass and GPS. For the first manual flights Samuel can choose Land until an RTL test passes. Samuel, 2026-11-28: a compass is fitted; the baseline keeps RTL, and he changes the parameter himself if a flight needs Land | Finding |
| B-F28 | The motor emergency stop (RC option 31) stops the motors only while the switch is high. On release while armed, the motors can start again. Test on the bench with props off; consider a latching switch. Answered 2026-11-28 by B-D10 (Provisional; Samuel's explicit yes is still open): option 31 leaves the baseline, the arm switch is the stop, and the FC disarms after the stop | Finding |
| B-F29 | The baseline has first-flight limits and FC failsafes that the SITL gate does not exercise (fence, battery failsafes, `WP_SPD*`, the mode-switch slots). Before autonomy, run the gate with the baseline as a defaults file | Finding |
| B-F30 | Nothing in B-D1 to B-D4 is Measured on hardware. The serial link ran on a pseudo-terminal, percepd on image files, the install in a Debian 13 ARM container (with systemd in a container), the parameter file in SITL | Provisional |
| B-F31 | Samuel, 2026-11-28: he sets the speed cap (the trial `v_max`, E1-D13) by hand between real flights and raises it as flights go well. There is no fixed step rule | Chosen |
| B-F32 | B-D5 as built. Baseline lines: `FS_GCS_ENABLE` 1 (RTL), `FS_GCS_TIMEOUT` 3, `MAV_GCS_SYSID` 1, `MAV_GCS_SYSID_HI` 0, `FS_OPTIONS` 16. Each name and value is in the ArduCopter 4.7.0 metadata (`SYSID_MYGCS` is `MAV_GCS_SYSID` in 4.7, B-F20). In the 4.7.0 source the ground-station failsafe counts a `HEARTBEAT` by its source system ID only (not by MAVLink type or component), and it is not active before the first one. The companion's heartbeat comes from system 1, component 191 (B-F3). The default 255 does not count it; `MAV_GCS_SYSID` 1 does. fc_link did not change. Timeout 3 s: one lost 1 Hz heartbeat does not trigger, and 3 s is also `GUID_TIMEOUT` | Chosen (Provisional) |
| B-F33 | SITL 4.7.0, 2026-11-28 (table in `v2/deploy/fc/README.md` §11.2; SITL test in `test_f_companion_loss.py`). GUIDED hover, the heartbeat stops: RTL after 3.0 to 3.3 s (11 runs; in 4 the real `companiond --real-fc` was killed, in 2 a ground station heartbeat from system 255 continued and did not hold the failsafe off). With `MAV_GCS_SYSID` at its default the companion's loss does nothing (2 runs). When the heartbeat returns, the FC reports `GCS Failsafe Cleared` and stays in RTL (4 runs). The radio failsafe still acts by itself, before or after (6 runs). The SITL test passes on the pinned SITL (B-F47). The cases that had 1 run of the 2 planned have their second run (B-F49) | Finding (simulated) |
| B-F34 | Pilot modes. With `FS_OPTIONS` 0 the failsafe forces RTL in ALT_HOLD (2 runs). Bit 4 (value 16) keeps pilot modes out: `GCS Failsafe - Continuing Pilot Control`, no mode change (4 runs). B-D6 needs that. Lint rule R11 was "`FS_OPTIONS` 0"; it is now "16, with bits 0 to 2 clear", which keeps its intent: no failsafe continues in GUIDED or AUTO. Consequence: the failsafe acts one time, when it starts. If the companion stops in ALT_HOLD and the pilot then selects GUIDED, the vehicle holds its position and the FC does not go to RTL (2 runs) | Finding |
| B-F35 | Before the first companion heartbeat after FC power-on the failsafe is not active. The pilot arms and flies in ALT_HOLD, and a ground station can arm and take off in GUIDED by MAVLink (2 runs). After a loss while disarmed the FC refuses to arm (`PreArm: GCS failsafe on`) until the heartbeat returns; armed on the ground, it disarms (2 runs) | Finding |
| B-F36 | fc_link sends its `HEARTBEAT` only in the `real_fc` mode ([F1] (c)). A SITL-mode link sends none, so the harness and the gate never start this failsafe and do not test B-D5. Also, with `MAV_GCS_SYSID` 1 the FC ignores the RC override of the mode switch that the harness pilot sends from system 255 (2 runs). Both points block B-F29 (the gate with the baseline as a defaults file). The decision that unlocks setpoints on a real FC must keep the heartbeat. No code change was made for B-D5 | Finding |
| B-F37 | A companion that starts again inside `FS_GCS_TIMEOUT` hides its loss from the FC: no failsafe. The new process is unprimed (E1-F6), so the vehicle holds its position in GUIDED. Seen in SITL with the real `companiond`: the next heartbeat came 2.0 s and 1.0 s after the last one (2 runs, B-F49). The Cubie service has `RestartSec=1`; the gap on the board is not measured. Options: a restart delay above the timeout, or no heartbeat from a companion that starts while the vehicle is airborne. Open for Samuel. Closed 2026-11-28 by B-D9 (built: B-F50 to B-F53) | Finding |
| B-F38 | A vehicle in LAND goes to RTL when the companion stops (2 runs, B-F49). `FS_OPTIONS` bit 3 would let it continue to land, but it changes the radio and battery failsafes too. Not set. Answered 2026-11-29 by B-D12: stage 1 needs a landing that continues, so bit 3 is set (`FS_OPTIONS` 24); B-F67 lists the side effects | Finding |
| B-F39 | Nothing in B-F32 to B-F38 is Measured on hardware. Not possible in SITL: the real UART, the Cubie's heartbeat timing under CPU load, its restart gap, the system ID of the owner's ground station, and RTL itself (B-F27). The bench checks are in `v2/deploy/fc/README.md` §11.3. Not tested at all: `FS_GCS_ENABLE` changed at run time, and the failsafe with no position estimate | Provisional |
| B-F40 | B-D7 is built. The T18 trigger in the mission is FC link down only. The mission still takes each ground heartbeat as an input (an HB can fire an "any" row). It also still keeps the stamp of the newest heartbeat, but nothing reads that stamp; it stays for the open items B-F42 and B-F44 and can go if both close without a use. `ground_link_timeout_ms` stays in the mission config and in `meta.config.mission`, so old and new recordings read alike; only the page's view reads it. The [M4] rank order does not change. T20 needs the FC link up and T18 needs it down, so the two cannot hold on one tick: `T20 > T18` has no case left | Finding |
| B-F41 | [R3] and old recordings. A recording in which the old rule fired (it has a `failsafe:ground_link` event) cannot replay, because this code never fires that rule. `replay` stops at that record with a clear error that names B-D7 (the precedent is E2a4-F11). Such a recording still reads, and the page still renders it ([U5]). A recording made before B-D7 in which the old rule did not fire replays as before (the committed touch-trial fixture does). New fixture `r_pre_b_d7_ground_link.jsonl`: made on commit 65f7522 with the U test bench; the present code cannot make it again. `meta.config` carries no code version, so the event is the only mark of such a recording | Finding |
| B-F42 | No event says "ground link lost" or "ground link back". Not built: it needs two new names in §4.6, which B-D7 does not cover, and a recording made before that change with a heartbeat gap in any state (a page closed on the ground, for example) would then no longer replay. What the operator sees now: a page that loses Wi-Fi shows `no answer from the companion (n polls)`. Its first poll after Wi-Fi returns is itself a heartbeat, so the `Ground link` row reads `up` at once, and nothing on the page says that the link was lost. `LOST` shows only to a poll that is not a heartbeat (no token, or another device) and in a replayed recording. The gap is in the recording, between the stamps of the `ground_hb` and `command` records. Option, open for Samuel: mission events `ground_link:lost` (first tick past the timeout) and `ground_link:up` (next heartbeat), with no state change | Finding |
| B-F43 | Text that B-D7 makes out of date, in rows and files this PR does not edit. E1-D15: its accepted consequence (a closed tab, then T18 and `RETURN`) no longer applies; the token rule stands and now decides only what the page shows and what is recorded as `ground_hb`. E1-F17: the failsafe it names is gone. §4.6 keeps the name `failsafe:ground_link` for old recordings. `PHASE_E1_BRIEF.md` 3.3 says "link loss -> RETURN"; that now means the FC link. Open question 27 of the working document (Wi-Fi range against the ground-link timeout) has an amendment note. The Cubie deploy README has no sentence on this rule | Finding |
| B-F44 | What a flight without the page does now. The Wi-Fi `abort` [M11] and `mark_complete` cannot arrive; the radio mode switch (T20) is the exit, as B-D6 intends. The trial goes on: the radio approve [F7] still engages the candidate, and a trial primed with `engage_preauthorized` engages by itself. A vehicle that finds no target searches until a T17 budget ends the flight (`flight_time_cap_s`, 180 s by default; battery; geofence). Before B-D7 each of these ended within `ground_link_timeout_ms` of the last heartbeat. Open for Samuel: should the companion refuse to engage (radio approve or preauthorized) while the ground link shows lost? Such a rule would only hold the vehicle back; no abort or failsafe would depend on it. Answered 2026-11-28 by B-D8: no such rule; the radio can approve | Finding |
| B-F45 | One closed-loop run on this change (S4, probe seed 2627120333, `--speedup 2`, 1 job, 2026-11-28): pass. The harness sent a ground heartbeat every 1000 ms; the FC-link blackout fired T18 from `TOUCH` with `failsafe:fc_link`; the recording replays. The gate and the probe batch were not run on this branch (other SITL jobs used the same Docker engine, E2a4-F16); the gate runs on the integrated result. Gate scenes S1-S6 and their seeds do not change | Finding |
| B-F46 | Emergency stop, tested on the pinned SITL (2026-11-28; default `+` frame, RC by `RC_CHANNELS_OVERRIDE`, speedup 2, each case 2 runs; option numbers checked against the 4.7.0 metadata). B-F28 is correct: with `RC7_OPTION 31` the outputs stop within 0.3 s, the FC stays armed, and the outputs come back within 0.3 s of the release (hover lost 16 to 21 m after a 1 s stop). The FC disarms by itself 5.0 s after the stop becomes active (half of `DISARM_DELAY`), also in the air; after that a release does not restart the motors. `RC5_OPTION 153` (ArmDisarm): a MAVLink arm is accepted with the switch low. `RC5_OPTION 165` (Arm / Emergency Motor Stop): with the switch low every arm path is refused and a forced arm gives no motor output; low to high arms in ALT_HOLD, does not arm in GUIDED or at boot; back to high within 5 s restarts the motors. Options 165 and 31 share one stop flag: a press on a channel with 31 clears a stop set by 165, so the two must not be used together. Proposal, in line with B-D6: `RC5_OPTION 165`, `RC7_OPTION 0` (or 81, Disarm), and `DISARM_DELAY 10` set in the baseline; this needs changes to lint rules R07 and R08 in `check_params.py` and to the fc README. Samuel was told on 2026-11-28 and did not object; no recorded yes yet. Not tested: the mission and the harness with this setup, real ExpressLRS channel values, the receiver failsafe output (it must be no pulses, not channel 5 low), the real ESCs. Recorded 2026-11-28 as B-D10 (Provisional, with `RC7_OPTION 0`). Built and tested on SITL, with the mission and the harness: B-F55 to B-F59 | Finding |
| B-F47 | The B-D5 SITL test (`test_bd5_sitl_heartbeat_loss_in_guided_gives_rtl` in `test_f_companion_loss.py`) ran on the pinned SITL for the first time (2026-11-28, Linux x86-64). It passed as written. The FC did what B-F32 and B-F33 say: no failsafe while fc_link's heartbeat runs; `GCS Failsafe` and RTL, still armed, after the heartbeat stops; a ground station heartbeat (system 255) at 1 Hz does not hold it off; `GCS Failsafe Cleared` when the heartbeat returns, and RTL stays. No difference from B-F32 to B-F39 was found. One change to the test: it reads the delay on the FC's clock (`ATTITUDE.time_boot_ms`) and not on the wall clock (doctrine rule 8), and its bounds are closer (0.1 s early, 1.0 s late). The delay was 3.1 s and 3.3 s (2 runs with a print). Two one-time checks, not kept: with the two `MAV_GCS_SYSID` lines left out of the SITL defaults no failsafe came in 6 s, and with the `FS_GCS_TIMEOUT` line left out it came after 5.0 s. The test failed both times, as it must. The skip is removed. 3 runs in a row passed, in 62.0, 61.7 and 61.7 s. About 42 s of each is the wait for the EKF to use GPS at speedup 1 | Finding (simulated) |
| B-F48 | `check_params.py sitl` for the 130-parameter baseline on the pinned SITL (2026-11-28, Linux x86-64): exit 0. 128 parameters read back equal, 0 differ. 2 are not in SITL and stay checked by the metadata only: `BRD_ALT_CONFIG`, `BRD_SER1_RTSCTS`, the same two as on 2026-11-27. The five B-D5 lines read back as the file has them. SITL sent its whole table (1375 parameters). Nothing was changed in the file or in the script | Finding (simulated) |
| B-F49 | Second runs of the six cases of `v2/deploy/fc/README.md` §11.2 that were short of their plan (2026-11-28, pinned SITL, speedup 1, Linux x86-64; the first runs were in the Docker container on a Mac). A new scratch script flew them, because the first script is not in the repo. The new one is not in the repo either. In each case the FC did the same as in the first run. Control (`MAV_GCS_SYSID` at its default, ground station connected): no failsafe in the 13 s after the stand-in's last heartbeat, then RTL 3.1 s after the ground station's last one. `companiond` killed (runs 3 and 4 of 4): RTL after 3.3 and 3.2 s. A second `companiond` started 12 s after the failsafe: `GCS Failsafe Cleared` 0.2 s after its first heartbeat, and RTL stays. Stand-in stops, then radio failsafe: RTL after 3.1 s, then `Radio Failsafe`, and RTL stays. LAND, stand-in stopped at 9.0 m: RTL after 3.1 s, at 7.7 m. Fast restart: no failsafe, GUIDED stays. One number differs there: the next heartbeat came 1.0 s after the last one, not 2.0 s. In the second run `companiond` was killed 8 ms after a heartbeat, and the new process sent its first heartbeat 0.97 s after its start. So the gap of a restart with no delay is the age of the last heartbeat at the kill (0 to 1 s) plus the start time of the process (about 1 s on this machine; not known on the Cubie). The first run did not record the age of the last heartbeat at its kill. Also seen: the FC forwards the Cubie program's `HEARTBEAT` (system 1, component 191) to SERIAL0. The ground station link got it 6 to 11 ms after `companiond` sent it. So Mission Planner on the bench can get heartbeats from a second component of system 1 (not checked on hardware) | Finding (simulated) |
| B-F50 | B-D9 as built. `skyweave-companion.service` has `RestartSec=5` (it was 1). Rule: `RestartSec` is more than `FS_GCS_TIMEOUT` plus 1.5 s; with the baseline's 3 s the floor is 4.5 s. Reason: the gap between the last heartbeat of the old process and the first of the new one is `RestartSec` or more. The start time of the program adds to the gap. The heartbeat phase adds 0 to 1 s, and it can be 0. The exit time does not shorten the gap. Of the 1.5 s, 0.3 s is the time the FC took to act after the timeout in SITL (B-F33) and 1.2 s is reserve. The margin was declared in the test before the measurement of B-F52 and was not changed after it. `RestartSteps` 4 and `RestartMaxDelaySec` 15 stay: the delays are 5, 6.6, 8.7, 11.4, then 15 s, never below `RestartSec` (systemd 255 source). If `RestartMaxDelaySec` is below `RestartSec`, systemd lowers `RestartSec` to it (`systemd-analyze verify` of systemd 255 reports that). Fast test `test_f_companion_restart.py`: it reads `FS_GCS_TIMEOUT` from the parameter file and the delay from the unit file; it fails for `RestartSec` 1, 3 and 4.5, for `RestartMaxDelaySec` 4, and for a baseline with `FS_GCS_TIMEOUT` 3.5 or more. The check is not in `check_params.py`: each rule there takes the FC parameter values only. The percepd unit keeps 1 s; percepd sends nothing to the FC. Cost: after a crash the page and the recording are away for 5 s or more plus the start time, and a `NOT READY` try at boot (access point not up yet) comes after 5 s, not 1 s | Chosen (Provisional) |
| B-F51 | Ways the companion can come back with no delay. They are not closed; the operator must know them (Cubie README 6.1). (1) `systemctl restart`, or `stop` and then `start` inside 3 s. (2) `install.sh` on a board in operation: it does `systemctl try-restart`. (3) A drop-in file on the board with a different `RestartSec`; the test reads the repository file only. (4) A restart of the board; the time it needs is not measured. (5) `systemctl reload-or-restart` and `try-reload-or-restart`: the unit has no reload command, so they must act as a restart; not verified. (6) A package tool that restarts services by itself after an upgrade (`needrestart` with unattended upgrades): it needs internet on the board, and it is not known if the board image has one; not verified. Rule for (1), (2) and (5): only with the vehicle disarmed. Disarmed, a hidden loss changes nothing, and a loss the FC sees blocks arming until the heartbeat is back (B-F35). SITL with a stand-in for systemd: a new start at once after a SIGTERM exit gave gaps of 1.25 and 1.37 s, no failsafe, GUIDED (2 runs). Looked at, no change needed: no second unit, timer or socket starts the companion; a second companion started by hand cannot run beside the first (the detection port is taken, so it stops with exit code 2 before it opens the FC link; checked with two processes and a TCP stand-in for the FC); `skyweave-run` replaces itself with the program (`exec`) and has no loop; the unit has no `ExecStartPre`; exit codes 1 and 2 (not ready, refused start) get the same delay, and such a process sent no heartbeat; exit code 78 gets no restart. Option, not built, open for Samuel: a start delay in the unit itself (an `ExecStartPre` sleep) would cover (1) and (2) too; it adds the delay to each start of the board | Finding |
| B-F52 | SITL 4.7.0, 2026-11-28, for B-D9 (table in `v2/deploy/fc/README.md` §11.6). Speedup 1, default quad, the five companion-loss lines as defaults, GUIDED hover at 10 m, a ground station heartbeat (system 255) at 1 Hz on SERIAL0. The real `companiond --real-fc` ran on SERIAL1's TCP port, started by `deploy/cubie/skyweave-run companion`. The machine has no systemd: a loop in a scratch script took its place (after the exit, wait `RestartSec`, start the launcher again). Heartbeat times are the arrival of the TCP segments at SITL's port (a packet socket on `lo`); the FC's answer is read on SERIAL0. Delay 5 s, signal right after a heartbeat (the shortest gap): SIGKILL, 3 runs, gap 6.12 to 6.14 s; SIGTERM (exit code 0 after 0.09 to 0.11 s), 3 runs, gap 6.17 to 6.38 s. SIGKILL 0.50 and 0.95 s after a heartbeat: 6.89 and 7.12 s. In all 8 runs the FC sent `GCS Failsafe` and went to RTL 3.01 to 3.33 s after the last heartbeat, 2.83 to 4.10 s before the new one; `GCS Failsafe Cleared` came 0.04 to 0.28 s after the new one; the FC stayed in RTL, armed. From its start to the first heartbeat the launcher needed 1.05 to 1.36 s (15 new starts). With the delay cut to 3.9 s, so that the gap is the smallest the unit permits (4.96 to 5.09 s, 3 runs), RTL came 1.80 to 2.08 s before the new heartbeat. Control with the old 1 s delay: gaps 2.19 and 2.26 s, no failsafe, GUIDED (2 runs); this repeats B-F37. SITL ran at 0.999 to 1.002 of wall time. One more start of the script stopped before its first case, by a fault of the script (a stream request sent during SITL boot was lost); corrected. The script and its outputs are not in the repo. No permanent SITL test was added: the fast test holds the tie, the B-D5 SITL test (it runs on the pinned SITL since B-F47) holds "RTL about 3 s after the last heartbeat", and a SITL test with a stand-in for systemd would assert no new fact (doctrine rule 7) | Finding (simulated) |
| B-F53 | Not measured for B-D9, because the board is necessary (this adds to B-F39). (1) systemd on the board. The restart lines ran under a systemd 255.4 user manager on a development machine (B-F54), so the systemd 255 behaviour is no longer the unknown. Unknown: the companion unit itself under the system manager of the board, with its user, its environment file and the journal. (2) The systemd version of the board's OS image. `RestartSteps` and `RestartMaxDelaySec` need 254; an older one ignores them and uses 5 s each time, which keeps the rule. (3) The start time of the companion on the Cubie; it only adds to the gap. (4) The time the board needs to start again after a power loss or a reset. (5) The heartbeat timing of the old process under CPU load, the real UART, and the real FC's failsafe timing (B-F39). (6) A companion that hangs and does not exit: by the code its heartbeat stops with its loop, so the FC acts; systemd starts nothing, because the unit has no watchdog. Not tested. Bench checks: Cubie README 6.1 and FC README §11.3 step 7 | Provisional |
| B-F54 | Review of the B-D9 build (2026-11-29, PR #12). Evidence from a development machine (x86-64, systemd 255.4), not from the board, and not Measured. Method: the four restart lines of the unit with a stand-in program (not the companion unit itself) under a real systemd user manager in a private mount namespace (`unshare --mount`, a tmpfs over `/run/systemd`). The reviewer's results: delays 5.22, 6.78, 8.82, 11.53, 15.07, 15.27, 15.06, 15.06 s (the v255 source gives 5 * 3^(i/4) s); the shortest of all 5 s samples was 5.02 s; timers fired 0.02 to 0.3 s late and never early; after a good run of 22 s the next delay was 6.63 s (the count is not set back); `RestartMaxDelaySec=4` gave 4.04 to 4.26 s (22 samples); exit code 78 with `RestartPreventExitStatus=78` gave `failed` and no restart; a child that ignores SIGTERM lived 9.4 s and the next start came 15.37 s after the kill (`TimeoutStopSec` cannot shorten the gap; the timer starts when the cgroup is empty); `systemctl kill` and `kill -9` waited the delay (8.88 s, 5.14 s); `systemctl start` and `daemon-reload` during the wait did not shorten it; `restart`, `try-restart`, and `stop` then `start` took 0.15 to 0.6 s; systemd 247, 252 and 253 do not have `RestartSteps` and `RestartMaxDelaySec`, 254 has them. Repeated by the builder with the same method (2026-11-29, 1 run each): delays 5.13, 6.74, 8.76, 11.49, 15.25 s; `kill -9` waited 5.05 and 5.19 s; a SIGTERM exit with code 0 also got a restart, 6.77 s later (the second step); `systemctl restart` of a running process started the new one 0.02 s after the exit and set `NRestarts` from 2 to 0; a `restart` during the wait started at once and left `NRestarts` at 2; 20 s of good run left it at 2; `reset-failed` set it to 0; `RestartMaxDelaySec=4` showed `RestartUSec=4s`. The other reviewer results were not repeated. Log text seen from that systemd: `Main process exited, code=killed, status=9/KILL` at the kill and `Scheduled restart job, restart counter is at N` at the end of the delay; a clean exit (code 0) writes no `Main process exited` line. The bench check (FC README §11.3 step 7) now times from that line to the launcher's `skyweave-run: start:` line. The first text of that step timed the companion's own log lines and could not fail, because the companion writes lines at its start only. The `journalctl` command was not run (no journal on that machine). How systemd reads the unit file against how the test reads it (`systemctl show -p RestartUSec`): `5s`, `5 s` and `5sec` give 5 s; a non-ASCII digit gives 100 ms; a line that ends with a backslash above `RestartSec=5` joins the two lines and gives 100 ms; two `RestartSec` lines give the last value. The test now takes ASCII digits only and reports a line that ends with a backslash. It reports and does not join, so it fails closed. From the reviewer, by source reading: ArduCopter 4.7.0 does its ground-station failsafe check in the 3 Hz loop, so the FC acts at most about 0.33 s after the timeout. That fits the 3.01 to 3.33 s of B-F52 and the 0.3 s part of the margin (B-F50). Known and deliberate, each fails closed: the test refuses a unit with `RestartSteps` and no `RestartMaxDelaySec`, and a unit with `Restart=on-failure`, though each can be a safe configuration. Open: nothing here says what the board's systemd does (B-F53) | Finding |
| B-F55 | B-D10 as built. Baseline lines: `RC5_OPTION` 165, `RC7_OPTION` 0, `DISARM_DELAY` 10 (the file now has 131 parameters). The hand-over and B-F46 give the same three values; B-F46 also names `RC7_OPTION` 81 (Disarm) as a second choice, which is not built and not tested. Each name and value is in the ArduCopter 4.7.0 metadata (downloaded again, the recorded hash): 165 is "Arm/Emergency Motor Stop", 0 is "Do Nothing", `DISARM_DELAY` has the range 0 to 127 s, and the metadata says that the delay is half while the emergency stop is active. The pinned SITL reads all three back. Lint: R07 is now "the arm switch on RC 5 is the emergency stop; nothing shares its stop flag" (`RC5_OPTION` 165, no option 31 on any channel, `RC7_OPTION` 0 in the file, `DISARM_DELAY` 10). R08 is now "no second arm switch; no transmitter arming in GUIDED"; it was "no arm switch". The rule numbers and the count (20) stay. The file from before B-D10 fails R07. `test_f_emergency_stop.py` tests both rules on the old values and on near misses (16 cases). fc_link, the mission, the tracker and the harness did not change. Changed 2026-11-29 by B-D12 (B-F65): `RC7_OPTION` is now 18, R07 no longer holds that line, and R21 does | Chosen (Provisional) |
| B-F56 | Arming and the stop on SITL 4.7.0, 2026-11-28 (tables in `v2/deploy/fc/README.md` §12.6; RC by `RC_CHANNELS_OVERRIDE` from system 255, the default quad, speedup 2, each case 2 runs, the 2 runs agree). With the switch low the FC refuses a MAVLink arm in ALT_HOLD and in GUIDED (`COMMAND_ACK` result 4, `Arm: Motors Emergency Stopped`) and the yaw stick. A forced MAVLink arm passes with no motor output, and the FC disarms 5.0 s later. Low to high arms in ALT_HOLD after 0.2 s. In GUIDED and in RTL it does not arm (`Arm: Guided mode not armable`, `Arm: RTL mode not armable`), and a MAVLink arm then passes. New against B-F46: a switch that is high when the FC starts leaves the stop active (`PreArm: Motors Emergency Stopped`); no arm passes until the switch goes low one time. The stop: switch low in a hover at 10 m, in GUIDED and in ALT_HOLD, puts the motor outputs at their disarmed value 0.22 to 0.26 s after the FC reads the channel (0.18 to 0.32 s over all cases). The hand-over said "disarms at once". That is not what the FC does: it stays armed, the mode does not change, and it disarms 5.0 s after the stop (half of `DISARM_DELAY`), as B-F46 says. The time from the transmitter to the FC is not in these numbers. The slow SITL test in `test_f_emergency_stop.py` keeps one flight, with the arm that fc_link itself writes: it passed 2 times (71 s each), and it failed with `RC5_OPTION` 0 in the file (1 run, on purpose) | Finding (simulated) |
| B-F57 | Switch high again, and `DISARM_DELAY` 10 (SITL, 2 runs each; README §12.6). Before the FC has disarmed, switch high brings the motor outputs back after 0.24 s, in flight too: a stop of 1.0 s in a GUIDED hover at 40 m cost 21 m, and the vehicle then climbed back in GUIDED (B-F46 saw 16 to 21 m with option 31). After the disarm in flight (hover at 160 m, disarmed at 95 m) the switch does not arm: in GUIDED `Arm: Guided mode not armable`, in ALT_HOLD with the throttle stick at centre `Arm: Throttle (RC3) is not neutral`; ALT_HOLD with the stick low was not tested. A MAVLink arm from the ground station passed in that fall, but the outputs came only to idle 2.0 s later, and the vehicle hit the ground. On the ground with low throttle and the switch high the FC disarms 9.9 s after arming, in ALT_HOLD, in GUIDED, and after a change from ALT_HOLD to GUIDED while armed. In flight nothing disarms (30 s hover in GUIDED with the throttle stick low, 30 s in ALT_HOLD). On the ground the time since arming counts for the stop too: armed for 6 s and then switch low gives a disarm at once; armed for 3 s gives a disarm 5 s after arming. The yaw stick (`ARMING_RUDDER` 2) still arms and disarms while the switch is high | Finding (simulated) |
| B-F58 | The mission and the harness with this setup. T01 needs a disarmed vehicle, T03 needs GUIDED and a disarmed vehicle, and [M12] asks for the arm one time (E1-F11). So the order of the pilot's two switches decides the launch. One closed-loop harness flight with the three lines in the SITL defaults file (S1, probe seed 3803085710, speedup 2, 1 job, 2026-11-28): pass, landed, the recording replays. Its pilot order: mode switch to RTL, arm switch high (no arm there), mode switch back, prime, mode switch to GUIDED. Three other orders, same seed, 1 run each. Switch low when the mode switch goes to GUIDED: `launch_stuck`; the FC refuses the arm and the mission does not ask again. Arm in the manual mode before the prime: the prime is refused (`rejected_state`) and the trial never starts. Prime, arm in the manual mode, then GUIDED: pass, but the mission waits for the FC's 10 s auto-disarm and then arms and launches by itself, 9.5 s after the mode switch. All four runs are scratch, not harness code: the committed harness cannot make them. Its pilot sends the mode switch on RC channel 5 (`ClosedLoop._send_rc`), which B-D10 makes the arm switch, and `ClosedLoop.sitl_instance` takes no baseline lines. A scratch script patched these two methods in its own process (mode switch on channel 6 with `FLTMODE_CH` 6, arm switch on channel 5). A committed route needs: a harness pilot with a mode channel and an arm channel, a way to put baseline lines into the defaults file, and a decision that this may change the launch of the gate scenes S1 to S6 (today a gate world adds nothing to the E1 launch). The whole baseline needs the two points of B-F36 too. The gate and the probe batch were not run on this branch. Open for Samuel: keep the pilot's order of the fc README §12.3, or let the mission ask for the arm again while it waits in `LAUNCH` (a T03 and [M12] change; then the arm switch is the last step of a launch). Answered 2026-11-29 by B-D11: the mission asks again for `launch_arm_window_ms` (built: B-F60 to B-F64). The order "prime, mode switch into GUIDED, arm switch high" is in B-F64 | Finding |
| B-F59 | B-D10 with the companion-loss lines of B-D5, and the radio failsafe (SITL, 2 runs each; README §12.6). With `MAV_GCS_SYSID` 1 the FC ignores an RC override from system 255 (B-F36) and accepts one from system 1. A test that plays the radio by override must then send it as system 1, and the FC takes it for the companion: overrides from system 1 held the companion-loss failsafe off for the 10 s tested after the heartbeat stopped, and `GCS Failsafe` came 2.9 s after the last override. So such a test cannot show a companion loss. The valid radio for a test with the B-D5 lines is SITL's own RC input port (UDP), which is not MAVLink. With it: the stop acts in a GUIDED hover while the heartbeat runs (0.28 to 0.32 s), and in RTL after a companion loss (0.20 to 0.24 s); with the failsafe on, the switch does not arm (`Arm: GCS failsafe on`); armed on the ground, a companion loss disarms after 3.0 s. A consequence for B-D6: an `RC_CHANNELS_OVERRIDE` of channel 5 from system 1, the Cubie's system ID, armed the vehicle in ALT_HOLD, and an override holds a channel for 3 s against the pilot's switch. fc_link has no code that sends an override ([F7]). With `RC_OPTIONS` bit 1 set in the defaults file (value 8738) the FC ignored that override and the radio still armed (2 runs); the line is not in the baseline, because it is outside B-D10. Open for Samuel. Radio failsafe (throttle channel below `FS_THR_VALUE`): while it is active the FC does not act on the switch (4 s tested, the motors ran in RTL); when the channel came back with the switch low, the motors stopped 0.3 s later. Not Measured, and not possible in SITL: the transmitter's real channel values, the delay of the link, what the ExpressLRS receiver sends on a link loss, the AM32 ESCs, the airframe (these runs used the default quad). The bench checks are in the fc README §12.7. Text that B-D10 makes out of date, in rows and files this PR does not edit: B-F22 ("the emergency stop on 7"), B-D6 item (e) (now B-D10), and `PHASE_E1_BRIEF.md` 3.11 (the guarded momentary stop) | Finding |
| B-F60 | B-D11 as built, in `mission.py` only. `core.py`, fc_link, the tracker and guidance did not change. What is asked: the same request as on entry, arm and takeoff to `search_alt` (fc_link writes the arm frame and the takeoff frame back to back). How often: on a tick, at most once per `exit_retry_ms` (1000 ms), counted from the newest request. That is the [M10] period and counting. Until when: the first tick that shows the vehicle armed; or more than `launch_arm_window_ms` (15000 ms) after the T03 stamp; or the mission leaves `LAUNCH`. With the defaults that is at most 16 requests. Each repeated request needs the T03 vehicle conditions, checked by the same code as T03 (`_launch_ready`). So no request goes out in a state in which T03 itself would not launch. Why the mission reads the armed flag and not the FC's answer: the result of an FC request does not reach the mission today. The core hands the requests to fc_link, and a `COMMAND_ACK` is not a mission input ([M2]). A new input kind is a contract change that B-D11 does not cover, and [M10] works from the vehicle state in the same way. What ends a stuck `LAUNCH` today: nothing of its own. T17 ends it (flight time since T03 above `flight_time_cap_s`: 180 s by default, up to 1800 s by the prime's range), and so do T18, T19 and T20. All of that is kept. `flight_time_cap_s` is too long to bound the requests, so the window is a new limit, on the requests only (B-F61). After the window the trial is stuck as it was before B-D11, and the way out is the same: mode switch out of GUIDED or abort, then prime again. Proposed, not built: an own `LAUNCH` timeout that ends the state when the window ends. It needs a new row in §4.2 and its own decision. Margin for an accepted arm: the armed flag must show within `exit_retry_ms` of the request, or the mission asks a second time. In 91 closed-loop SITL recordings of 2026-11-28 made on main (70 gate, 21 probe) it showed 205 to 248 ms after the request (heartbeat at 2 Hz), and each recording has one request. What the FC does with a second request while it is armed on the ground was not tested by the building session; the review tested it (B-F83). Edge cases, logged and not built for: with `exit_retry_ms` 0 the T03 tick asks two times and every later tick asks one time, which is 302 requests in the 15 s window at 20 Hz (the review's count; run again through the mission by the building session); an arm and a disarm that both fall between two heartbeats (500 ms) are not seen, and the mission asks again | Chosen (numbers Provisional) |
| B-F61 | Hazard side of B-D11 (brief 3.10: a vehicle that arms near people). New with B-D11: the vehicle arms and takes off at the moment the FC first accepts an arm while the mission is in `LAUNCH` and inside the window. Before, that moment could only be the T03 tick. Ways that moment can come without the pilot's arm switch, and what bounds each. (1) A pre-arm check that clears by itself (EKF, GPS quality, the fence's need for a position, `PreArm: GCS failsafe on` of B-D5, battery). Bound: at most 15 s after the T03 stamp, and T03 needs the pilot's move into GUIDED after the prime (E1-D4, unchanged). Before B-D11 this case ended in a stuck `LAUNCH`. (2) An FC without the arm-switch option: the baseline on main, and the SITL gate. There the first request is normally accepted and nothing changes. If it is refused, case (1) applies. So on main the change is real: a launch can come up to 15 s after the mode switch, not only at the mode switch. (3) The pilot's mode switch. Out of GUIDED: T20 fires on the first tick after the heartbeat that shows the new mode. Then the requests end, and a later move into GUIDED does not start them again (the mission is in `LAND` and needs a prime). ArduCopter 4.7.0 sends a `HEARTBEAT` at once on every mode change (`ArduCopter/mode.cpp` line 441 at tag `Copter-4.7.0`; the reviewer's reading of the source). So the time from the mode change to T20 is about one tick (50 ms), plus the link. In that time a request can still reach the FC just after the pilot left GUIDED. What the FC does with the arm and takeoff pair in another mode (the reviewer's runs on the pinned SITL, 2026-11-29; the building session did not run them): LOITER: arm accepted, takeoff accepted. STABILIZE: arm accepted, takeoff failed. RTL: arm failed (`RTL mode not armable`), takeoff failed. The baseline switch is ALT_HOLD / GUIDED / RTL. A move to RTL is safe. A move to ALT_HOLD inside that time could leave the vehicle armed on the ground (from the source, not flown). The mission is then in `ABORT` and `LAND` and sends nothing, because [M10] never overrides a pilot mode; the pilot holds an armed vehicle in a pilot mode. On main this race existed only at the T03 tick. With B-D11 it exists at each request, one per second for up to 15 s. With that heartbeat, a move out and back is missed only when both moves fall inside one tick; it then changes nothing. A mode that the FC refuses (no position) gives no GUIDED and no T03, as before. (4) An arm from another sender (a ground station) while the mission asks. If a request follows before the mission sees the armed flag, the FC can accept its takeoff. If the mission sees the armed flag first, it asks no more and nothing takes off. This case is reasoned, not tested. The transmitter cannot arm in GUIDED (`GUID_OPTIONS` 0). (5) A disarm after an arm in the same `LAUNCH`: the pilot's stop (arm switch, yaw stick), the FC's auto-disarm, a crash check. Without a guard the next request would arm the vehicle again within 1 s, against the pilot's stop. (6) FC link loss and a companion restart: T18 leaves `LAUNCH`, and a restarted companion is unprimed (E1-F6). No request. Guards built, and why. The armed rule, for (5): the first tick that shows the vehicle armed ends the requests for that `LAUNCH`. The window, for (1) and (2): the only limit that existed is `flight_time_cap_s`, which is minutes. The T03 vehicle conditions on every request. One `fc_request:ARM_AND_TAKEOFF` event per request and `launch_arm:expired` at the end, so the page (state `LAUNCH`, `disarmed`, recent events) and the recording show that the mission is asking. E1-D4 is not weakened: no request goes out before T03, and T03 did not change. What the operator gets: the page as above, and the FC's own status text for each refused request (on SITL `Arm: Motors Emergency Stopped`, one per request). The Cubie plays no tone in `LAUNCH`: the tone table has none, and a new tone needs a §9 row and a tune in fc_link, which B-D11 does not cover. `launch_arm:expired` is not an all-clear. The operator may conclude one thing from it: the mission sends no further request in this `LAUNCH`. The operator may not conclude that the vehicle will not arm. The FC can still accept a request sent just before the window ended. Sequence from the review, run again through the mission by the building session (a scratch script): the arm is refused until exactly T03 + 15000 ms; the 16th request goes out at +15000 and the FC accepts it; at +15050 the newest heartbeat (2 Hz) still says disarmed, so the mission logs `launch_arm:expired`; T04 follows at +17250 and the vehicle takes off. The code matches [M12]. The all-clear is: the page shows `disarmed` and a state that is not `LAUNCH`. Rule for the operator, not enforced by code: do not go near a vehicle whose page shows `LAUNCH`, with or without `launch_arm:expired`. First move the mode switch to RTL or send abort, then wait for `LAND` and `disarmed`. Do not use ALT_HOLD for this, see (3). Test gap, logged and not closed (the commit that adds this text changes documents only): no test has the first armed snapshot on a tick after the window. A mutant that checks the window before the armed flag passes all 19 new tests (the review's finding; run again on a copy by the building session: `test_m_mission.py` and `test_r_replay.py`, 210 passed). With that mutant a vehicle first seen armed after the window gets a false `launch_arm:expired`; no request changes. One M test would close it. Not covered: a pre-arm check that clears inside the window was not flown on SITL (only the arm switch was); what the real FC and its buzzer do on 16 refused arms; the delay of the real transmitter. The value 15 s is a first guess: long enough for the pilot's last step, short enough that a late launch is still the launch the pilot asked for. Open for Samuel: the value, and whether he wants a tone while the mission asks | Finding |
| B-F62 | [R3] and old recordings. Chosen: a new config key that an old recording does not have and that then reads as "off". That is the way of B-F1 (`real_fc`) and of the [R2] camera names (and of E2a5-F6, §11.6). Not the B-F41 refusal. Reasons: the old rule is exactly known (one request on entry) and costs one line; and a recording with a refused arm has no event that marks it (B-F41 had `failsafe:ground_link`), so a refusal could not find it. `launch_arm_window_ms` is always written to `meta.config.mission`. A mission object without it reads as 0 ([R2]): one request, no `launch_arm:expired`. Every other mission key stays required. A misspelled `launch_arm_window_ms` in a recording's mission object also reads as 0, with no error: `MissionConfig.from_obj` ignores unknown keys (it did so on main before B-D11). A live program cannot meet this, because `companiond` builds the config from the code defaults. Tested: (a) the committed touch-trial fixture has no key and replays exactly. (b) New fixture `r_pre_b_d11_refused_arm.jsonl`, made with the code of commit 893e84d (main before B-D11) and that commit's R bench, plus an arm switch on the FC peer: 5000 ms in `LAUNCH` with a refused arm and one request. It replays exactly. Read with the window at 15000 it does not match, so the absent key must not read as the new default. The present code cannot make this fixture again. (c) A recording made now through fc_link, with an arm refused four times and then accepted, replays exactly; with the key at 0 it does not match. Consequence: `meta.config` has one more key, so a tool that compares whole config objects sees old and new recordings as different | Chosen |
| B-F63 | Test changes for B-D11. No existing test was deleted or weakened, and no existing assertion changed. No test pinned "the mission asks one time" over more than one retry period: E1-F11 was a finding without a test. `test_m_effects_are_takeoff_on_launch_and_tones_on_tone_states` pins one request per `LAUNCH` entry in a script whose vehicle is airborne 50 ms after T03; it passes unchanged and still holds for an accepted arm. The drone fast tier went from 624 to 643 passed, 1 skipped. New in the M series (`test_m_mission.py`, 17 cases, all named `test_m12_b_d11_...`): a refused arm asked again and accepted on the fourth request, with the event per request; no second request when the first is accepted; a disarm after an arm is final; the T03 vehicle conditions (4 cases); the default against the §9 text; the window boundary (at, 1 ms past) with `launch_arm:expired`; the flight-time budget still ends a stuck `LAUNCH`; each exit of `LAUNCH` ends the requests and a new trial starts them again (T17 to T20, 4 cases); window 0 is the old rule; the config key. New in the R series (`test_r_replay.py`, 2 cases): tests (b) and (c) of B-F62. One change to test support code: the R bench's FC peer (`_FakeFc`) has an arm switch. It is high by default, so the existing touch trial is the same: recorded by base and by head it is byte-identical but for the new meta key. Mutation checks, run by hand and not kept as tests: 8 mutations of the new code (window `>` to `>=`, period `<` to `<=`, no armed rule, no T03 conditions, default 14000, window 0 not off, no expiry event, absent key reads the default). Each one failed at least one new test. A ninth mutant, found by the review, passes them all (B-F61, test gap) | Finding |
| B-F64 | B-D11 results, 2026-11-29. Nothing here is Measured. The gate claim (with the first arm accepted, nothing changes): base (893e84d) against head, 12 scripted trials through `CompanionCore` with a scripted FC that sends real MAVLink frames (a scratch script, not in the repo). 11 trials are byte-identical in every record (inputs, mission states, acks) and in every FC request and setpoint; the one difference is the new meta key. They are: touch trials with the armed flag 0 to 950 ms after the request, a standoff with `mark_complete`, a Wi-Fi abort and a mode-switch abort in `SEARCH`, an abort, a mode-switch abort and an FC link loss in `LAUNCH` after the arm, and a flight-time budget. The 12th is the boundary on purpose: the armed flag shows 1050 ms after the request; head asks a second time and base does not. SITL, pinned ArduCopter 4.7.0, each command through `swrun sitl`. (a) `tests/drone/test_f_sitl.py`: 3 passed (126 s). (b) One closed-loop harness flight with the unchanged setup (S1, probe seed 3803085710, speedup 2, 1 job): pass, landed, the recording replays; one arm request; armed flag 205 ms later. (c) Scratch runs, not harness code. They use the route of B-F58 (a finding on branch `claude/b-d10-emergency-stop`, not merged; it is not in this file yet): a script patches the harness pilot in its own process (mode switch on channel 6, arm switch on channel 5) and adds `RC5_OPTION 165`, `RC7_OPTION 0`, `DISARM_DELAY 10`, `FLTMODE_CH 6` and `RC6_OPTION 0` to the SITL defaults file. Same scenario, seed and speedup. Order "prime, mode switch into GUIDED, arm switch high 3 s later" (2 runs, they agree): pass, landed, the recording replays. Requests 0, 1000, 2000, 3000 and 4000 ms after T03. The FC refused the first four (`COMMAND_ACK` result 4, `Arm: Motors Emergency Stopped`) and accepted the fifth. The switch went high 2868 and 2890 ms after T03. The request 110 to 132 ms after that was still refused, because the FC had not yet acted on the switch; the launch came with the next request. Armed flag 4210 and 4220 ms after T03. So the pilot waits up to about 1.2 s after the switch. Control, the same order on the base code (1 run): `launch_stuck`, one request, refused. That is the case of B-F58. Arm switch never high (1 run): 16 requests, 0 to 15000 ms after T03, all refused; `launch_arm:expired` at 15050 ms; the mission stayed in `LAUNCH`; the harness ended the run 30 s after T03 (`launch_stuck`, the harness's own limit); the recording replays. The stop guard (1 run): arm switch high as above, low 2.6 s after the armed flag, high again 6 s later. That was 650 ms after the FC had disarmed and still inside the window. No request followed the accepted one, and the vehicle stayed disarmed (`launch_stuck`; the recording replays). Not done by the building session: the E1 gate (the main session ran it after the review, B-F83) and the probe batch (not run); a pre-arm check that clears by itself; any run on hardware; a committed harness route for an arm switch (B-F58 lists what it needs). Text that B-D11 makes out of date. On main: none found; the fc README notes on `GUID_OPTIONS` and [M12] still hold. On branch `claude/b-d10-emergency-stop` (not merged; decision B-D10 and finding B-F58 are there and not in this file yet), in files this PR does not edit: the fc README §12.2 (the pilot's order; the "do not use" row "Arm switch low, then the mode switch into GUIDED"; open point 2, "the mission asks for the arm one time"), B-F58 ("the mission does not ask again", and its open question, which B-D11 answers), and B-D10 ("T03, [M12] and E1-D4 stand": [M12] now changes; T03 and E1-D4 stand). Note 2026-11-29, after the two branches were joined (commit 0ac459b): the fc README text that this row names is now in §12.3 and in point 10 of §12.9, and both name B-D11. The "do not use" row "Arm switch low, then the mode switch into GUIDED" is gone from the README. B-F58 has its answer note | Finding (simulated) |
| B-F65 | B-D12 as built, the FC side. Stage 1 is RC channel 7 high: `RC7_OPTION` 18 (LAND Mode; the file held 0). Stage 2 is RC channel 5 low: `RC5_OPTION` 165 and `DISARM_DELAY` 10 stay as B-D10 set them. Two more lines keep a landing from being ended by the FC itself: `FS_OPTIONS` 24 (bits 3 and 4; the file held 16; B-F67) and `PILOT_THR_BHV` 0 (a new line; B-F72). The file now has 132 parameters. Each name and value is in the ArduCopter 4.7.0 metadata (the recorded hash; `meta`: 132 names, 0 failed, and 0 failed against 4.7.1): 18 is "LAND Mode", `FS_OPTIONS` bit 3 is "Continue if landing on any failsafe", `PILOT_THR_BHV` bit 1 is "High throttle cancels landing". The pinned SITL reads the file back: 130 equal, 0 differ, 2 not in SITL (`BRD_ALT_CONFIG`, `BRD_SER1_RTSCTS`). Lint: R21 is new (RC 7 selects LAND; no second LAND switch). R22 is new (`PILOT_THR_BHV` is in the file with bit 1 clear). R11 now wants `FS_OPTIONS` 24 and names the missing bit. R07 no longer wants `RC7_OPTION` 0, because channel 7 has a new job and R21 holds its value. The rule numbers stay; there are 22 rules. The file from before B-D12 fails R11, R21 and R22. `test_f_emergency_stop.py` has 12 new lint cases (the three old values, near misses, and one value that must pass). Two B-D10 cases on `RC7_OPTION` changed their expected rules: 31 now fails R07 and R21, and a missing line fails R21 where it failed R07. One slow SITL test is new: the LAND switch in a GUIDED hover gives LAND, the landing continues when fc_link's own heartbeat stops, and the FC disarms on the ground; its radio is SITL's RC input port (B-F59). It passed 3 times (64 to 65 s each). It failed 2 times on purpose against a changed copy of the file (`FS_OPTIONS` 16; `RC7_OPTION` 0). The slow tests of B-D10 (71 s) and B-D5 (62 s) pass with the new lines. fc_link, the mission, the tracker and the committed harness did not change. No parameter-write path was added. The channel plan is the one that B-D13 builds on (5 arm and stage 2, 6 mode, 7 stage 1, 8 approve); no SITL result gave a reason to change a channel or an option value | Chosen (Provisional) |
| B-F66 | The three candidates for "the same control a second time" (fc README §12.8). A: two channels in the FC, parameters only (built, B-F65). B: one channel with two functions in the FC. C: one button, and the transmitter makes the two channels. How 4.7.0 reads the two options (source `RC_Channel.cpp`, `RC_Channel_Copter.cpp`; SITL, 2 runs each): a switch channel is low below 1200 us, high above 1800 us and middle between; a new position must hold for 0.2 s. Option 18 sets LAND at the change to high. At middle it does nothing. When the channel leaves high (to middle or to low) while the mode is LAND, the FC goes back to the mode of the mode switch. So two channels with option 18 would cancel one another (R21). Option 165 reads low as stop, middle as "stop released, no arm" and high as arm. One channel has one option. So no value gives "LAND at the middle and motor stop at high": B needs a Lua script on the FC. Its cost, from the 4.7.0 source and metadata, nothing built: `SCR_ENABLE` 1 and an FC restart; a script file on the FC's SD card that the parameter file cannot carry and `check_params.py` cannot see; a script heap of 200 kB by default on boards of the 1 MB memory class (the class of the MatekH743 build was not checked); and when the script stops (a Lua error, no memory, a bad card) the stop that lives in it is gone, with a message and a refused arm on the ground and nothing in its place in flight. B adds a failure point that A does not have, and it gives nothing that C does not give. B is Rejected for now and not built; whether an FC-side option stays in the repo is open with Samuel. C is what Samuel chose on 2026-11-29 ("One button pressed twice"); B-D13 builds it for the Pocket, and its FC side is A. A LAND slot on the mode channel, driven by the transmitter together with channel 7, is a fourth idea: see B-F69 | Finding; B is Rejected |
| B-F67 | `FS_OPTIONS` bit 3 ("Continue if landing on any failsafe") is needed for stage 1, and it is in the baseline now (value 24). SITL, 2 runs each with 16 and with 24 (fc README §12.5, rows 11 to 14). With 16 a stage 1 landing became RTL in three cases: 3.0 s after the Cubie stopped (the vehicle climbed 2 m; this is B-F38 with the pilot's switch), at a radio link loss (and it stayed in RTL when the link came back with channel 7 still high), and at the low-battery failsafe. With 24 the landing continued in all three (`GCS Failsafe - Continuing Landing`, `Radio Failsafe - Continuing Landing`, `Battery Failsafe - Continuing Landing`). What else the bit changes, from the source (`events.cpp`) and SITL: (a) the same three failsafes keep each landing, also one that the pilot did not ask for, and the landing part of RTL; (b) in the landing part of RTL the FC changes to LAND at the failsafe and waits 4 s before it goes on down (2 runs for companion loss, 2 for radio loss); (c) a failsafe in the first 4 s of a LAND makes the descent wait until the landing is 4 s old (3.5 s seen); (d) a vehicle that lands away from home in a link loss stays there and does not come home. Not changed: companion loss in GUIDED still gives RTL (the slow test of B-D5 passes with 24), companion loss in ALT_HOLD still gives `Continuing Pilot Control`, a radio loss in GUIDED still gives RTL (2 runs). The EKF failsafe and the fence do not use the bit. The critical-battery failsafe is a landing by itself (source; not run). B-F38 said "not set" because of the side effects. They are listed here for Samuel: the question is his | Finding (simulated) |
| B-F68 | Stage 1 from each state, and the landing (SITL, 2 runs each; fc README §12.5 rows 1 to 10, §12.6). The radio was SITL's RC input port, and a stand-in for the Cubie sent fc_link's heartbeat as system 1. Channel 7 high gave LAND 0.18 to 0.28 s after the FC read the channel, from: GUIDED with velocity setpoints of 2 m/s at 10 Hz that went on after the switch (the vehicle stopped in 1.7 m, and more than 230 later setpoints had no effect); a GUIDED hover; RTL that the pilot selected; RTL from the companion-loss failsafe; an ALT_HOLD flight; a GUIDED takeoff climb at 3.6 m (the vehicle climbed 1.3 m more, then landed); and with no position after 25 s without GPS (LAND needs none; there is then no position hold). Armed on the ground before the lift-off, it gave LAND and a disarm 1.2 s later, and the vehicle stayed on the ground. In a LAND that ran already nothing changed. LOITER is not on the baseline's mode switch and was not tested. The landing from the search altitude of 10 m: 0.50 m/s (`LAND_SPD_MS` 0.5; the slow rate holds below `LAND_ALT_LOW_M`, 10 m by default), on the ground 20.4 s after the switch, `Disarming motors` 2.4 to 2.5 s after the touchdown. Horizontal move 0.02 m from a hover with no stick and no wind. With the roll stick at 1800 us the vehicle moved at 0.76 m/s and stopped when the stick was back. The throttle stick did nothing. After the landing the FC is disarmed in LAND and refuses the arm switch and a MAVLink arm (`Arm: Land mode not armable`). The default quad of SITL is not this airframe, and there was no wind | Finding (simulated) |
| B-F69 | Stage 1 does not hold itself (SITL, 2 runs each; fc README §12.5 rows 17 and 20 to 28). The FC acts on the change of channel 7, one time. After that LAND is a mode like each other mode, and each of these ended the landing with channel 7 still high: a move of the mode switch (ALT_HOLD 0.18 s later, then RTL; LAND did not come back); a MAVLink mode command (RTL or GUIDED from the Cubie's system ID, RTL from a ground station); a crossing of the FC fence (RTL at once). And channel 7 low again ended it: the FC went to the mode of the mode switch 0.4 to 0.5 s later. With the switch at GUIDED the vehicle stopped its descent and stayed in GUIDED: it hovered with a live and silent Cubie; it flew the setpoints of a stand-in that still sent them (2.0 m/s); and with the Cubie stopped it hovered with no RTL, because the companion-loss failsafe acts one time, when it starts (B-F34). The transmitter's series `tx_restart_stage_1_lost` of B-D13 gave the same: the landing continued through the link loss, and 0.48 s after the link was back with channel 7 low the FC was in GUIDED. No FC parameter makes LAND stay. What FC parameters can do: `FLTMODE_GCSBLOCK` (not in the baseline) made the FC refuse GUIDED over MAVLink from both system IDs, while the mode switch still selected it and RTL and LAND over MAVLink still passed; the parameter has no bit for RTL or LAND. The scratch value reached SITL as 16777200 (bits 4 to 23), because `SitlInstance` writes its extra lines with 6 digits. A LAND slot on the mode channel (`FLTMODE5` 9, 1621 to 1749 us; not in the baseline) held LAND when channel 7 alone went low, and channel 6 and channel 7 sent in one frame gave LAND with no race, because both ask for the same mode. This differs from B-F78, which rejected the idea for a race. Its second reason stands: after a transmitter restart both channels come back together, so the slot does not help there, and the pilot loses the mode switch while stage 1 is on. To ask for LAND a second time the FC needs channel 7 low and then high: a low pulse of 0.3 s gave LAND again 0.6 s after its start, and in a landing that still ran it cost 0.1 s in GUIDED and no height. With the one-button logic of B-D13 a second press is stage 2, so the pilot has no second stage 1 while the transmitter holds the first one. The pilot's rule: do not move the mode switch in stage 1, and watch that the vehicle goes down | Finding (simulated) |
| B-F70 | Stage 2 in each state (SITL, 2 runs each; fc README §12.5 rows 30 to 39). Channel 5 low put the motor outputs at the stop value 0.20 to 0.32 s after the FC read it: in a stage 1 landing at 6 m (on the ground 1.4 s later at 9.7 m/s), from a GUIDED hover at 10 m with no stage 1 (1.9 s, 11.8 m/s), in RTL, in a landing after the Cubie had stopped, and in the landing of an EKF failsafe with no position. The FC disarmed 5.0 s after the stop each time. Channel 5 low 0, 50, 200 and 500 ms after channel 7 high, 0 being the same RC frame: LAND came 0.22 to 0.24 s after channel 7 and the stop 0.26 to 0.30 s after channel 5, each time; nothing was lost. The series of B-D13 for press 1, press 2, the arm switch and a double tap gave the same times. Short pulses: channel 5 low for 100 and 160 ms did nothing; 300 ms stopped the motors for 0.3 s, and the vehicle lost 7 m from a 20 m hover before it flew again. Channel 7 high for 100 and 160 ms did nothing; 300 ms gave LAND for 0.5 s. So the FC needs a value for 0.2 s or more, as the source says. In a radio failsafe neither stage acts (confirms B-F59 on the RC input port): with channel 5 low in the loss the motors ran for the 5 s tested, in RTL and in a stage 1 landing, and they stopped 0.30 s after the link was back. A channel 7 that went high in the loss gave LAND 0.32 s after the link was back. Nothing gives a motor stop in a link loss; rule B-D6 keeps the Cubie and Wi-Fi out of this function. The cost of stage 2 is a fall | Finding (simulated) |
| B-F71 | What the mission does when the FC goes to LAND under it. From the code (`mission.py`; §4.2, [M10], [G10]): in a flying state the mission sees a mode that is not GUIDED and goes to `ABORT` (T20, `failsafe:mode`), then to `RETURN` (T21), then to `LAND` (T23, because the mode is LAND). It asks for RTL only while its newest snapshot says GUIDED, so it asks for nothing, and guidance sends no setpoint while the mode is not GUIDED. One closed-loop harness flight showed it (S1, probe seed 3803085710, speedup 2, 1 job, 2026-11-29; a scratch pilot, because the committed harness has one switch channel, B-F58): channel 7 high 5.0 s after `ENGAGED`; 3 more setpoints in the next 0.3 s, with no effect; `ENGAGED` to `ABORT` after 0.35 s, `RETURN` after 0.36 s, `LAND` after 0.40 s; no RTL request; on the ground after 25 s, disarmed after 26 s; the recording replays. A second scratch flight took channel 7 low again 4 s after the switch: the FC went back to GUIDED, the mission stayed in `LAND`, and guidance sent a zero-velocity setpoint at 10 Hz, as [G10] says for an exit state with the FC in GUIDED. The vehicle stayed in GUIDED, armed and in the air, for the 88 s to the end of the run. T17 (flight time, battery) does not apply in `LAND`, so only the pilot or an FC failsafe brings the vehicle down then. A hazard on the ground, read from the code and not run: after a stage 1 landing the mission is in `LAND` and takes a new prime (T24). If the mode switch is still at GUIDED, the reset of channel 7 moves the FC from LAND to GUIDED, and T03 takes that for the pilot's launch move. SITL showed the FC half: with channel 7 low again, the mode switch at GUIDED and the arm switch high, a MAVLink arm passed. The pilot's rule: mode switch to ALT_HOLD before the reset. No mission code changed | Finding |
| B-F72 | Other things in the FC that touch a stage 1 landing (SITL, 2 runs each; fc README §12.5 rows 15 to 19). The throttle stick: with `PILOT_THR_BHV` bit 1 (value 2) a full stick in the landing took the FC to LOITER after 0.44 s; with 0 it did nothing. So the baseline holds `PILOT_THR_BHV` 0 and R22 checks bit 1. Bit 0 (a throttle stick with a spring) stays free for the owner. The fence: a landing that crossed the circle fence at 80 m (the pilot pushed the pitch stick) went to RTL at once (`Circle fence breached`). After channel 7 low and high again the FC was in LAND and stayed there. `FENCE_OPTIONS` bit 0 would refuse that second mode change while the breach lasts (source `mode.cpp`; not run); the Copter default is 0 and the baseline does not set the line. The GPS: when it stopped 2 s after stage 1, `EKF Failsafe` came 8 s later and the landing went on with no position hold (2.8 m of drift, 0.75 m/s at most, no wind). When it stopped in a GUIDED hover, the FC landed by itself after 8.1 s (`EKF Failsafe: changed to Land Mode`), and stage 2 still worked. The GPS was stopped with a scratch RC option (`RC9_OPTION` 65) in the defaults file; no parameter was written. Not tested: wind, the vibration failsafe, the crash check, the critical-battery failsafe | Finding (simulated) |
| B-F73 | A faulty Cubie can block both stages with RC overrides (SITL, 2 runs each way; fc README §12.5 row 29). With `MAV_GCS_SYSID` 1 (B-D5) the FC takes `RC_CHANNELS_OVERRIDE` from system 1 (B-F59). A stand-in on SERIAL1 sent channel 7 low and channel 5 high at 5 Hz. The pilot's stage 1 did nothing: the FC read 1000 us on channel 7 and stayed in GUIDED. The pilot's stage 2 did nothing: the FC read 2000 us on channel 5 and the motors ran. The radio acted 3.1 s after the last override. An override of channel 7 that started in a landing ended it (GUIDED after 0.5 s). With `RC_OPTIONS` bit 1 ("Ignore MAVLink Overrides", value 8738) the FC ignored the overrides and both stages acted as with no override. No code of the companion sends an override ([F7]), so this needs a software fault that makes one. But B-D12 says that no single failure of the Cubie's software may stop a stage, and without the bit that is not true for this fault. The same holds for a GUIDED mode command (B-F69, `FLTMODE_GCSBLOCK`) and for a parameter write, which was not tested because no test here writes a parameter. `RC_OPTIONS` bit 1 is not in the baseline: it was Samuel's open question before B-D12 (B-F59), and this PR does not decide it. Recommendation: set it. What the Cubie's code can send at a wrong time is smaller: setpoints and a LAND request do nothing in LAND; an RTL request ends the landing, and the mission sends RTL only while its snapshot says GUIDED ([M10]) | Finding (simulated); open for Samuel |
| B-F74 | The ground, power-on and transmitter cases, and what is not shown (fc README §12.5 rows 23 to 26 and 40 to 62). The channel series of B-D13's reference model (`f_radio_estop_sequences.json` at commit 30b2635) were played on SITL's RC input port, 2 runs each. A transmitter that sends nothing was played as a radio failsafe (throttle channel at 900 us), because this SITL setup has no "no frames" input. Results: `tx_restart_idle`: RTL in the loss and after it; channel 5 high in the first frame back stopped nothing and armed nothing. `tx_restart_stage_1_kept` and `tx_off_and_on_stage_1`: the landing continued in the loss and after it. `tx_restart_stage_1_lost`: B-F69. `tx_restart_stage_2_kept`: stopped and disarmed before the loss; nothing after it. `mode_switch_moved_in_stage_1`: B-F69. `power_on_arm_high` on a disarmed FC that saw channel 5 low before: the FC armed in ALT_HOLD 0.3 s after the link was back, and the motors turned at idle 2 s later. This is a hazard on the ground, and no FC parameter closes it: option 165 skips only the first read after the FC's own start. `reset_on_the_ground`: the FC disarmed 5.0 s after the stop; at the reset it went to the mode of the mode switch and stayed disarmed; channel 5 high then did not arm in GUIDED. `ground_button_test` and `power_on_latches_saved`: LAND, then ALT_HOLD, disarmed all the time. `stage_1_short_tap`, `double_tap`, `stage_1_then_stage_2`, `stage_1_then_arm_switch`, `arm_switch_stop`, `stage_2_arm_switch_cycled`: LAND and the stop as in B-F70. Hand-made cases: with channel 7 high when the FC got power, it started in LAND (2.7 s after the start) and refused each arm; when the mode switch then moved to GUIDED it left LAND, a MAVLink arm passed, and the vehicle flew with channel 7 high. So the FC does not refuse a launch with channel 7 high, and with the logic of B-D13 the first press in flight would then be stage 2. The order of the reset: channel 7 low and then channel 5 high arms in ALT_HOLD; channel 5 high first, or both in one frame, is refused in LAND and not tried again, so the arm switch must go low and high once more; no order armed the FC by itself in GUIDED. Single failures are rows 47 to 62 of the README. Not tested: LOITER; stage 2 in a takeoff climb; wind; a parameter write over MAVLink; an FC power loss or restart in flight; the committed harness with a second switch channel (B-F58 stands); the gate and the probe batch were not run on this branch. Not Measured, and not possible in SITL: the transmitter's real channel values and its restart time, the time of the radio link, what the ExpressLRS receiver sends on a link loss, the AM32 ESCs, the airframe (the runs used the default quad). The bench checks are in the fc README §12.7 and in `v2/deploy/radio/README.md` §8. Text that B-D12 makes out of date, in rows and files this PR does not edit: B-F22 and B-D6 item (e), and `PHASE_E1_BRIEF.md` 3.11 (the guarded momentary stop). Note 2026-11-29, follow-up: `tx_restart_stage_2_kept` is row 63 of the README now, the ten series that this row does not name are played, and a lost stage 2 latch is run: B-F84 | Finding |
| B-F75 | The RadioMaster Pocket's controls, for B-D13 (read 2026-11-29). Top: SA (2 positions, stays, LED) left outer, SB (3 positions) left inner, SC (3 positions) right inner, SD (2 positions, stays, LED) right outer. Back: SE, a momentary push button under a shoulder for an index finger, and the S1 dial. Front: trims, SYS, RTN, PAGE, TELE, MDL and the wheel, which a thumb reaches only when it leaves the stick. Sources: RadioMaster "POCKET Quick start guide" page 2; EdgeTX 2.12.5 `radio/util/hw_defs/switch_config.py` (`pocket`: SA 2POS, SB 3POS, SE TOGGLE on the left side, SD 2POS, SC 3POS on the right side). The side of SE on the radio is not confirmed: the guide draws the back as a mirror view. The vibration motor is not confirmed (EdgeTX builds the target with haptic). SE is the only momentary control and the fastest to reach with both thumbs on the sticks. Proposed assignment (`v2/deploy/radio/pocket/assignment.yaml`): SE stop button, SD arm switch (up is low), SC mode switch (up ALT_HOLD, centre GUIDED, down RTL), SA approve switch, SB and S1 not used. Reason: the stop button is on one hand, the direct motor stop and the RTL abort are on the other. Weak point: SA and SE are on the same side. The choice is Samuel's | Finding; the assignment is Provisional |
| B-F76 | EdgeTX facts that the transmitter logic of B-D13 rests on (source tag `v2.12.5`, commit `0ebe2e9`, read 2026-11-29; the README of `v2/deploy/radio/` names each file). The latest stable release is 2.12.5 (2026-10-17); 3.0.0 is a release candidate. A model is `MODELS/modelNN.yml` on the SD card, and EdgeTX lists every such file at start. The Pocket uses the 128x64 model table (`mixData`, `expoData`, `logicalSw`, `customFn`, `switchWarning`, `moduleData`). The reader takes no comments and needs no checksum line. Plain logical switches are worked out in each mixer cycle. Sticky and Edge switches and every delay and duration move on a 0.1 s tick, so a sticky switch can miss a press shorter than 0.1 s. A sticky switch acts on a change from off to on of its set or clear input. A mix line with Replace replaces the lines above it while its switch is on; lines run top to bottom. At power-on and at a model load all logical switches start false; a sticky switch with `lsPersist` is then set from the state in the model file. The Pocket writes the model file 5 s after the last change (`WRITE_DELAY_10MS` 500; no backup RAM on its STM32F407xE) and at a normal switch-off, and writes nothing after a watchdog restart. At a normal start the radio checks throttle, switches and the checklist before it sends; a key skips the throttle and the switch warning; a momentary switch cannot be in the switch warning. After a watchdog restart it skips the checks and sends at once. The menu "Reset flight" sets all logical switches back. For a CRSF module `crsfArmingMode` 0 is "Arm using CH5"; with 1 the arm state comes from a switch and not from the channel 5 mix. Not confirmed: that a version before 2.12 keeps sticky switches over a restart | Finding |
| B-F77 | ExpressLRS facts for B-D13 (documents at expresslrs.org and source master `d633a05`, release 4.1.0, read 2026-11-29). Channel 5 is the arm channel: 1 bit, in every packet; the bit is 1 above 1500 us, and the receiver puts out 1000 or 2000 us. Hybrid: channels 6 to 11 carry 2, 3 or 6 positions and take turns, one in each packet (7 slots). Wide: channels 6 to 12 carry 64 positions (8 slots). A centred 3-position switch arrives as 1500 us in Hybrid and as 1507 us in Wide (worked out from `crsf_protocol.h`, not seen on a receiver); ArduCopter reads GUIDED from 1491 us, so the margin below the centre is 9 us. Update time, worked out as packet rate divided by slots: channel 5 takes 2, 4, 6.7 and 20 ms at 500, 250, 150 and 50 Hz; channel 7 takes 14, 28, 47 and 140 ms in Hybrid and 16, 32, 53 and 160 ms in Wide. With the arm channel high, dynamic power is fully on, race telemetry stops telemetry, and the module's buttons, "Bump to Share" and VTX admin are off; the "Switch Modes" page names no other change with channel 5 low. On a link loss the receiver sends no channel frame on CRSF: it sends a frame only when a packet came (`SerialCRSF.cpp`, `devSerialIO.cpp`); the documents do not say it. So the FC sees a loss as missing frames (`FS_THR_ENABLE` 1, `RC_FS_TIMEOUT` 1.0 s), which is the "no pulses" rule of B-F46. Model Match: with a mismatch the link connects and the receiver sends nothing to the FC. Version 4 has "Arm using CH5" (default) and "Arm using Switch". Nothing here is Measured | Finding |
| B-F78 | ArduCopter 4.7.0 source facts that shape B-D13 (tag `Copter-4.7.0`, read 2026-11-29; `RC_Channel.cpp`, `RC_Channel_Copter.cpp`, `Copter.cpp`, `mode.h`). A switch must be stable for 0.2 s before the FC acts. Option channels are read 10 times each second in channel order; the mode channel is read in the 250 Hz loop. Option 18 high sets LAND; when the channel leaves high the FC goes to the mode of the mode switch, only if the mode is still LAND. The mode channel acts on each change of its position. LAND is not armable. Only at the first radio read after the FC starts is the arm switch position taken with no action. Consequences. (1) If the transmitter loses the stage 1 latch, channel 7 goes low and the FC leaves LAND for the mode of the mode switch (GUIDED at centre). (2) The option "the stop logic also moves channel 6 in stage 1" is Rejected: a move of channel 6 is a mode command, ExpressLRS sends channels 6 and 7 in different packets, and the FC would take one of the two last (a race); after a transmitter restart the override is lost with the latch. (3) A pilot who moves the mode switch in stage 1 makes the FC leave LAND while channel 7 stays high; LAND does not come back, and the next button press is press 2. (4) After a link loss, a channel 5 that comes back high where it was low is a low-to-high change. None of this was run in SITL on this branch. Note 2026-11-29, after the merge with the FC side (B-D12): the FC side ran these cases on the pinned SITL. (1) is shown: fc README §12.5 row 23, B-F69. (3) is shown: row 26. (4) is shown: the FC armed in ALT_HOLD, row 43, B-F74. (2) differs in one part. The FC side put a LAND slot on the mode channel (`FLTMODE5` 9, 1621 to 1749 us, not in the baseline) and changed channel 6 and channel 7 in one frame. The FC went to LAND with no race, because both channels ask for the same mode, and it held LAND when channel 7 alone went low (2 runs; B-F69, B-F66, fc README §12.9 point 4). This row does not name the mode that channel 6 would select, and the baseline has no LAND position on the mode channel. Not shown: the two channels in different ExpressLRS packets. The restart reason of (2) stands (B-F69). The option stays Rejected and not built. Both READMEs say the same (radio README section 3.6, fc README §12.9 point 4) | Finding |
| B-F79 | B-D13 as designed (`v2/deploy/radio/README.md` section 3; values in `channel_contract.yaml`). States: IDLE, STAGE 1 (channel 7 high, latched), STAGE 2 (channel 5 low, latched). Press 1 acts on the press with no hold time; a press of 0.02 s or more latches within 0.15 s, and channel 7 is high with the press itself. Stage 2 needs a new press that is held for 0.5 s and whose hold ends 2.0 s or more after stage 1 (lockout). Taps, bounce, a button that stays down, and a held press inside the lockout give stage 1 only. Cost: the button gives stage 2 at the earliest 2.1 to 2.2 s after press 1, and 0.6 to 0.75 s after the start of a valid press 2; the arm switch gives it at once. Channel 5 is high only when the arm switch is high and stage 2 is not latched: the latch can pull it low and cannot push it high, so the arm switch is a direct path. Channel 7 is also high while the button is down, with no latch in that path. Channel 6 is the mode switch alone. Reset: arm switch low, throttle below -90 % and button up, all for 6.0 s; 6.0 s is above the FC's 5 s disarm time after a stop, and a fast test ties it to `DISARM_DELAY`. Power-on: idle, channel 5 is the arm switch; it is not forced low, because a transmitter that restarts in flight must not stop the motors. The latches are saved and come back after a restart that is later than 5 s after their last change. Feedback: voice "landing" with a tone and a haptic each 10 s; voice "motor off" with a siren and a haptic each 5 s; an alarm tone when the button is down for 5 s; a tone when the latches clear. Pre-flight: throttle warning, switch warning (arm, mode and approve switch low), a checklist; a saved latch or a stuck button is announced and keeps the FC in LAND or stopped. Every time and value is Provisional. Note 2026-11-29, after the merge with the FC side: the FC does not stay in LAND by itself. On SITL, with channel 7 high and the FC in LAND, a move of the mode switch took the FC out of LAND, and it was armed and flown with channel 7 still high (fc README §12.5 rows 40, 41 and 52; B-F74). So the announcement and the reset are the protection for a saved stage 1 latch and for a stuck button. A saved stage 2 latch keeps channel 5 low, and the FC then refuses an arm. A second point from the FC side: the mode switch must be at ALT_HOLD before the reset, because the reset puts the FC back in the mode of the mode switch (rows 42 and 44; B-F71). The radio README sections 3.7, 3.8 and 6 now say both | Chosen (Provisional) |
| B-F80 | B-D13 as built, all under `v2/deploy/radio/`. `channel_contract.yaml`: channels, roles, values, tolerances, times. `estop_reference.py`: our model of the logic in Python, on a 10 ms step with a 0.1 s logic tick as on the Pocket; it is not EdgeTX and runs on no transmitter. It writes `v2/tests/drone/fixtures/f_radio_estop_sequences.json`: rows of time, channel 5, channel 6, channel 7 for 26 named press sequences (taps, holds, the arm switch, resets, power-on cases, transmitter restarts with the latch kept and lost, the mode switch moved in stage 1); null means that the transmitter sends nothing. `pocket/model_skyweave_UNTESTED.yml`: the EdgeTX 2.12.5 model, 10 logical switches, 12 mix lines, 8 special functions, model name `SW-UNTEST`. `test_f_radio_estop.py` (fast tier, 129 tests and 1 expected failure, under 2 s): the contract against the FC file (`RC5_OPTION` 165, `FLTMODE_CH` 6 and the mode of each position with its tolerance, `RC8_OPTION` 0) and against the companion's `LinkConfig` (channel 8, 1700 us); every transition and fault case on the model; the Pocket file against the contract and against EdgeTX 2.12.5's key names and enum spellings (`pocket/edgetx_keys.json`, taken from the EdgeTX source). 18 hand mutations of the model, the contract and the Pocket file each failed the tests (a scratch script, 2026-11-29). The channel 7 test is an expected failure on this branch: the FC file at 6ecc822 holds `RC7_OPTION` 0, and the FC-side branch of B-D12 sets 18; the mark must go at the merge. The contract's centre tolerance had to be 8 us, not 30: 1470 us is ALT_HOLD. The Pocket file was NOT loaded on a radio and NOT run in the EdgeTX simulator. The tests cannot show that the radio's reader takes the file, what each `def` string does there, or which physical position is "up". Note 2026-11-29: the two branches are joined. Commit 0ac459b removed the expected-failure mark, because the FC file now holds `RC7_OPTION` 18. `test_f_radio_estop.py` has 130 tests and no expected failure | Finding |
| B-F81 | What the transmitter cannot guarantee in B-D13, and hazards to know. (1) A transmitter that restarts less than 5 s after press 1 comes back idle with channel 7 low, and the FC leaves LAND (B-F78). A new press is then press 1 again, not press 2. After a watchdog restart EdgeTX saves nothing more. (2) A restart less than 5 s after stage 2 comes back with channel 5 high. (3) After a power loss the Pocket starts in the normal way and shows the throttle and the switch warning; a pilot who moves the arm switch up to satisfy it stops the motors when the link returns. (4) Power-on with the arm switch high sends channel 5 high from the first frame; the switch warning can be skipped with a key. (5) The mode switch moved in stage 1 ends the landing, and the button is then one press from stage 2 (B-F78). (6) The EdgeTX menu "Reset flight" and a model load clear the latches. (7) ExpressLRS "Arm using Switch" takes channel 5 away from the mixer: stage 2 from the button would not reach the FC. (8) A different model memory on the same radio has none of this logic; Model Match with its own receiver number keeps other models off the vehicle. (9) The stop does not act during a radio failsafe (B-F59). (10) A stuck button gives stage 1 and can never give stage 2; the arm switch is then the only stage 2. Options not built, for Samuel: a restart with the arm switch high comes back as stage 1 (it covers case 1, and it turns RTL into a landing after every restart); a lockout below 2.0 s. Note 2026-11-29, after the merge with the FC side: the FC half of these cases ran on the pinned SITL (fc README §12.5; B-F69, B-F70, B-F74). (1): row 23; the FC was in GUIDED 0.48 s after the link was back, and a new press gave LAND again. (3): row 34; the motors stopped 0.30 s after the link was back with channel 5 low. (4): row 43; the FC armed in ALT_HOLD. (5): row 26. (9): row 34, for both stages. (2) was not run. The radio README section 10 gives each result | Finding |
| B-F82 | Not verified for B-D13: everything on the real radio. Nothing is Measured. The bench procedure is `v2/deploy/radio/README.md` section 8, propellers off, each step with a pass line. Part A, the transmitter alone (31 steps): the controls and their EdgeTX names; switch, throttle and checklist warnings; channel values on the channel monitor; press 1 latches, also for the shortest tap, 10 of 10; double tap, 6 taps and a 10 s hold give no stage 2; a hold inside the lockout is used up; stage 2 after 0.5 to 0.8 s of hold; the latches against the arm switch, the mode switch and the sticks; the three reset conditions and the 6 s; the latch kept over a switch-off and over a power loss later than 5 s, and lost inside 2 s; a stuck button at power-on; "Reset flight"; stopwatch times. Part B, with the FC (16 steps): the channel values in microseconds, with the centre between 1492 and 1508; LAND from the tap and the mode back at the reset; no arming in LAND; stage 2 with the arm switch high and the FC's disarm; no channel 5 low on a link loss; what the FC does when the transmitter comes back with the arm switch high, armed and disarmed; the latch kept and lost over a transmitter power loss with the FC in LAND; the mode switch moved in stage 1; Model Match. Part C, with motor power and no propellers (4 steps): the times from the tap to LAND and from the hold and from the arm switch to the motor stop, on film. Needed from the FC-side SITL work of B-D12 (README section 10): the fixture sequences on SITL's RC input port; a landing that continues through a transmitter restart; the vehicle and the mission after channel 7 comes back low in LAND; the mode switch moved in stage 1; power-on with the arm switch high; the reset after a landing; the real restart time of the transmitter is a bench value, the 4 s in the fixture is a guess. Open for Samuel: the controls, the three times, his EdgeTX version, his ExpressLRS version, packet rate, switch mode, "Arm using" and Model Match. Note 2026-11-29: the FC side ran the list "Needed from the FC-side SITL work" on the pinned SITL (B-F68 to B-F74; fc README §12.5 and §12.6). The radio README section 10 now gives the result for each point, and marks as "not shown" what the FC README does not have. The restart time is still a bench value | Finding |
| B-F83 | Review of B-D11, 2026-11-29: an independent review session, and the gate run by the main session. The building session did not run the SITL cases of this row; it only records them. Duplicate requests. An arm while armed returns ACCEPTED and does nothing (`GCS_Common.cpp` line 5243 at tag `Copter-4.7.0`; the reviewer's reading of the source). A second takeoff 1.0 s after the first, with the vehicle still on the ground, was ACCEPTED, and the climb went on to 9.95 m. A second takeoff 4.0 s after the first FAILED (`can't takeoff again!`) and had no effect. Both are the reviewer's runs on the pinned SITL. The mission reads no ack, so a duplicate cannot put it out of step. This answers the open point of B-F60. The gate. The E1 gate on commit bfe99c4 (the B-D11 branch merged with main of 2026-11-29), `--jobs 4 --speedup 2`, quiet machine: 70 of 70 green. S2 p95 miss 0.146 m in both repeats. S1 hold p95, worst: 0.380 m. S6 lock retention 1.00. Each of the 70 recordings holds exactly one `fc_request:ARM_AND_TAKEOFF`. A simulated result, not Measured. The probe batch was not run. Wording corrections after the review. They are inside B-D11 and change no behaviour; the commit changes documents only, so the gate ran on the code as it is. [M12] said that the retry period is "counted from the request on entry". It now says "counted from the newest request". That is what the code does, and what B-F60 and the M test say. [M12] named T17, T19 and T20 as the exits after the window. It now names T18 too: an FC link loss also leaves `LAUNCH`. The §4.6 row of `launch_arm:expired` now says that the event is not an all-clear (B-F61), and "no snapshot had shown the vehicle armed" where it said "the vehicle not armed". The B-D11 row keeps its text as recorded. Its sentence on the exits after the window has the same T18 omission; [M12] is the clause that holds. Rows changed with this one: B-F60 (the count for `exit_retry_ms` 0), B-F61 (the all-clear, item (3), the operator's rule, a test gap), B-F62 (a misspelled key), B-F63 and B-F64 (references) | Finding (simulated) |
| B-F84 | Follow-up of 2026-11-29 on B-D12 and B-D13, from the FC side's own run records and new runs (pinned SITL, the radio on the RC input port, 2 runs each; fc README §12.5 rows 63 to 66 and its table of the other series). (1) `tx_restart_stage_2_kept` was played in the first session (2 runs) but had no row in the README; it is row 63 now, and the result in B-F74 stands. (2) Ten of the 26 fixture series were not played in the first session: `flight_no_press`, `stage_1_press`, `tap_then_early_hold`, `first_press_held`, `second_press_across_lockout`, `second_press_too_short`, `reset_blocked_by_throttle`, `reset_blocked_by_button`, `power_on_arm_low`, `power_on_button_stuck`. They are played now, on the committed fixture (the same bytes as at 30b2635) and the baseline lines as they are. Each gave what the rows of the same kind give: no press, nothing; a press, LAND after 0.28 s; channel 5 low, the stop after 0.28 to 0.30 s and the disarm 5.0 s after it; a stuck button at power-on, LAND and disarmed. So all 26 series are played. (3) A stage 2 latch that is lost (scratch series, not in the fixture). Stage 2 in a GUIDED hover at 10 m, then a radio failsafe, then the link back with channel 5 high and channel 7 low. With the link back 2 s or 4 s after the stop command, the motors started again 0.28 to 0.30 s after the link was back: the FC was still armed, and in RTL from the failsafe, so it flew (the SITL vehicle took off again after its fall at 11.8 m/s). This held with the failsafe starting in the fall (0.5 s after the stop) and on the ground (3 s after the stop; there the failsafe did not disarm, because the FC had not taken the stopped vehicle for landed). With the link back 7 s after the stop the motors stayed stopped: the FC had disarmed 5.0 s after the stop, so the disarm time of the stop (half of `DISARM_DELAY`) runs in a radio failsafe too, and channel 5 high after it did not arm (`Arm: RTL mode not armable`). So a transmitter restart after stage 2 can spin the propellers of a vehicle that fell, if the latch is lost and the link is back less than 5 s after the stop. B-F81 point (2) names the transmitter half of this case. The baseline did not change. Ways to close it are in the fc README §12.9 point 14; the cheapest is a pilot rule: after stage 2 from the button, also set the arm switch to disarmed. Open for Samuel. Text that these results make out of date, in a file this row's session may not edit: `v2/deploy/radio/README.md` section 10 says that `tx_restart_stage_2_kept` is not in the FC README and that a lost stage 2 latch is not shown | Finding (simulated); open for Samuel |
| B-F85 | The LAND slot on the mode channel with the two channels at different times (follow-up to B-F69 and B-F78; pinned SITL, speedup 1, 2 runs for each gap; fc README §12.5 row 67). Scratch value `FLTMODE5` 9. Channel 6 to the slot (1685 us) and channel 7 high were sent 14, 60 and 160 ms apart, in both orders; the FC saw them 0 to 20, 40 to 60 and 140 to 160 ms apart (its channel report has a 20 ms step). Each time the FC made one mode change, to LAND, 0.20 to 0.27 s after the first of the two channels, and no other mode came between. Both channels back, in both orders, gave one change to GUIDED. So SITL shows no race for a LAND slot at these gaps, as with both channels in one frame. A real ExpressLRS link was not used. The option stays Rejected for the second reason of B-F78: after a transmitter restart both channels come back together, and the pilot loses the mode switch while stage 1 is on. Nothing was built | Finding (simulated) |

### 11.5 E2a-4 world-angle tracking (2026-11-28)

Work item E2a-4 of `PHASE_E2_BRIEF.md` implements V-D10. The PR that adds
this block edits [P2], [G1], [K1] and [K2], adds [P2b], and changes the
tracker, the track packet and guidance [G1]. Guidance laws, the commit gate,
the terminal segment and gate scenes S1-S6 do not change. The tracker's
constants are the E1 numbers; nothing was tuned. Numbers are Provisional;
none is Measured.

| ID | Item | Label |
| --- | --- | --- |
| E2a4-F1 | Tangent-plane filter ([K1]). The reference direction is the track's first line of sight. The plane's first axis lies along the camera's X axis at birth. Coordinates are scaled by the lens `f`, so one unit is one pixel at the image center and the E1 filter constants (`*_px*`) keep their names and values. With the 806 px lens the same constants stand for angles 24 % larger than with the 1000 px lens. Re-centering past `recenter_deg` = 5 deg keeps the line of sight and its rate; the filter covariances are carried over unchanged (the plane's scale changes by under 1 % at 5 deg) | Chosen (numbers Provisional) |
| E2a4-F2 | Box size stays a filtered quantity in raw pixels, not in angle. Reason: [G2] range, the [G4] fill, [G6] and the V-D9 width rate all read pixel sizes, and the detector reports pixels. Consequences, not measured as a problem: off the optical axis a pixel covers a smaller angle, so [K2] is more lenient there (centers are closer in the plane by about cos^2 of the off-axis angle: 0.75 at 30 deg, 0.41 at 50 deg); a box is not turned when the image turns about the line of sight (yaw with `cone_up`); with a wide lens a target's pixel size changes as the vehicle turns, and the size filter sees that as a size change | Chosen |
| E2a4-F3 | Attitude-degraded detection frames are dropped whole ([K1]). Reason: without the attitude at `t_cap` a box has no world direction and a track has no image position, so there is nothing true to associate or to publish. It is one path, the dropped-frame path of [S11]. The other candidate, a miss for every track, kills a confirmed track after `coast_cap` + 1 frames (350 ms at 60 fps), sooner than `track_timeout_ms` (500 ms). Consequences: with no `ATTITUDE` from the FC there are no tracks at all (bench: percepd and the companion without a live FC show no track); the companion logs a warning at most once per 5 s, and the UI does not show it. An attitude gap longer than `track_timeout_ms` ends the engagement by timeout, while the tracker still holds the track. The E1 pixel tracker kept tracking through an attitude gap | Chosen |
| E2a4-F4 | Track packet fields ([P2], [P2b]): `los_n`, `los_e`, `los_d` (unit vector, NED) and `dlos_n`, `dlos_e`, `dlos_d` (1/s). All six or none. The decoder rejects a `los` whose norm is not 1 within 1e-6. New golden `track_los.json`; the `track.json` golden keeps its bytes | Chosen |
| E2a4-F5 | `u`, `v_px` are the filtered line of sight projected into the raw image with the attitude at `t_cap`. `du`, `dv` are the image rate of the line-of-sight rate with the camera held at that attitude; they are 0 for a static target while the vehicle turns. They are no longer the rate at which `u`, `v_px` change from packet to packet. Nothing in the stack reads `du`, `dv` today. When the line of sight has no image (behind the image plane, or outside the lens model) `u`, `v_px` keep their last values and `du`, `dv` are 0 ([P2b]); a reader that de-rotates such `u`, `v_px` gets a stale direction, and guidance does not (it reads `los`) | Chosen |
| E2a4-F6 | [G1] path: guidance takes the tracker's line of sight from the packet. A packet without the fields is de-rotated from `u`, `v_px` as before, so recordings made before V-D10 and hand-made track packets still work. A fast test shows the two paths agree to 1e-9 on every packet of a run with yaw and pitch, with and without the `k1` = -0.3 placeholder lens. Consequence: in `COASTING` the yaw law follows the world prediction | Chosen |
| E2a4-F7 | Tests. The K tests now give the tracker its attitude from a real `VehicleState` fed `ATTITUDE` frames. Two K tests that pin exact IoU values ([K2] tie, `iou_min` boundary) moved their boxes to the image center, where the tangent plane is the image plane; they assert the same facts there. Four other tests now feed `ATTITUDE` so their tracker has an attitude at `t_cap` (the percepd chain test, two replay tests, the S3 dropout test). No test was deleted | Finding |
| E2a4-F8 | Probe re-run (P1-P7, probe seeds 0-2, speedup 2, 4 jobs, 2026-11-28), set against the same probes run on `main` the same day. 8 of 21 runs pass their checks (`main`: 7; the PR #3 baseline: 9). All 21 recordings replay exactly ([R3]). World angles remove the self-rotation part of V-S8. On P4 the one-hit tracks fall from 11 and 8 to at most 1 (seeds 4073897063 and 4253150160), and over 8 P4 probe seeds from 31 to 7. Under P6's frame drops the lock holds more often (seed 2288985223: 3 engages to 1, lock 0.83 to 1.00; seed 3035280999: 4 engages to 2, lock 0.68 to 0.86). P1, P2, P3 and P7 do not change. P3's lock loss (0.22 to 0.24 on two seeds) is not the vehicle's own yaw, as V-S8 says. The kite sits at the top edge of the frame, and each track ends when its box is clipped away there (V-S7). P4 still fails its S2 checks: the commit is out of reach for a 0.3 m target (V-D4) | Finding |
| E2a4-F9 | Track-birth gate (E1-D2) not built. Measured on 8 P4 probe seeds: every plane is confirmed within 4 frames of its first box and stays engaged (lock 1.00). What is left: a thin box (29 x 10 px) that moves 6 to 8 px per frame across its short side, in world angles, misses the IoU gate against a new track, which predicts no motion. That gave up to 3 one-hit tracks on one seed (confirmation 50 ms later). A center-distance or Mahalanobis gate at birth would remove it. Trigger: a recorded run where a target is not confirmed, or is confirmed too late to engage | Deferred |
| E2a4-F10 | [R3] across platforms. The tracker now uses `sin`, `cos` and `sqrt`. A recording replays its `track` records exactly on the platform that made it. Exact replay on another platform (board to laptop) depends on both math libraries rounding alike; this is not checked. The pixel tracker used only `+ - * /` | Finding |
| E2a4-F11 | Recordings made with the tracker in the core before this change (E2a-3 to 2026-11-27) do not replay: their `meta.config.tracker` has no `recenter_deg`, so the read fails with a clear error. `meta.config` carries no tracker version | Finding |
| E2a4-F12 | Attitude timing now enters the filter. A box is de-rotated with the attitude sample for its `t_cap`: receive-time stamps (E1-F8), 50 Hz, linear interpolation, and the newest sample held when the box arrives before the next `ATTITUDE` (up to 20 ms, 0.9 deg at 45 deg/s). In the pixel tracker this error reached guidance only. Not measured on hardware. Mapping `time_boot_ms` (E1-F8) would reduce it | Finding |
| E2a4-F13 | A box clipped at the frame edge has its center inside the frame while the target's center is outside. Its line of sight is biased toward the frame, and [S8] attributes it to no object. When that happens at T07, the first later packet attributed to the target counts as a retarget (P3 seed 1608225309). The scorer was not changed. A clipped box stays at the edge in the image while the vehicle pitches, so in world angles it moves; a thin one then misses the IoU gate. P1, whose target sits at the top edge, shows more one-hit tracks there (8 on `main`; 10 and 16 in two runs here, 3 seeds each) | Finding |
| E2a4-F14 | The attitude history holds 1 s of samples ([F2], `ATTITUDE_KEEP_MS`). A detection frame that arrives more than about 1.1 s after its `t_cap` is older than every stored sample by more than `attitude_bound_ms`, so it is attitude-degraded and dropped (E2a4-F3): a detector that slow gives no tracks. The CPU detector's latency on the Cubie A7S is not known (B-F12); percepd logs `infer_ms`. If it is near 1 s on the bench, keep a longer attitude history ([F2] allows it). The pixel tracker did not depend on this | Finding |
| E2a4-F15 | A held attitude sample puts a false rate into a track. [G1] holds the newest sample when a frame arrives before the next `ATTITUDE`, up to `attitude_bound_ms` (100 ms) old. While the vehicle turns, boxes de-rotated with a held sample drift in world angles, and the filter reads the drift as target motion. Seen in one gate run under host stalls (2026-11-28, S2 seed 1158975863, repeat 2, first attempt): the FC frames stopped for 220 ms; over the next 6 frames the track's rate went from 0.01 to 0.54 rad/s; the frames after them were dropped (E2a4-F3); after the gap the prediction was 114 px off the box, and the balloon got a new id. In runs without stalls 98 % or more of the frames lie between two samples, and no sample is held longer than 7 ms. Not built for. Remedy if it costs a run: drop a frame whose sample is held more than about 30 ms (one constant in [K1]), or map `time_boot_ms` (E1-F8). It matters for E2b, because PN reads `dlos` | Finding |
| E2a4-F16 | E1 gate on this work (`--jobs 4 --speedup 2`, 2026-11-28). First attempt, with another SITL job on the same Docker engine: repeat 1 green (35 of 35); in repeat 2 the harness fell up to 3.6 s behind SITL and 3 of 20 S2 runs failed (one went to `RETURN` on `failsafe:fc_link`, two never finished RTL after the pass). The FC-link failsafe fires in every airborne state (T18), so the first of them ends in `RETURN` whatever the tracker does; its engaged track had been lost 350 ms earlier (E2a4-F15). Second attempt, engine otherwise idle: 70 of 70 green, both repeats, every recording replays; S2 p95 miss 0.149 m in both repeats. With E2a4-F3 and E2a4-F15 an attitude gap can now end an engagement, where the pixel tracker rode through it. So the gate needs `--speedup 2` and a quiet host; the README's note that speedup 4 gives gaps up to 800 ms under Rosetta now matters more | Finding |
| E2a4-D1 | Samuel, 2026-11-28 (closes the proposal in E2a4-F15): the tracker drops a detection frame whose attitude comes from a held sample that is too old. A frame whose `t_cap` lies between two `ATTITUDE` samples is used as before. A frame newer than the newest sample is used only if that sample is at most `attitude_hold_max_ms` old (new tracker config key, default 30, Provisional); otherwise the frame is dropped whole and counted, the same path as an attitude-degraded frame (E2a4-F3). The PR edits [K1], cites this ID, and reports how many frames the rule drops in probe runs without stalls (the target is none) and in a run with a forced attitude gap. Guidance [G1] and `attitude_bound_ms` do not change | Chosen (Provisional) |
| E2a4-F17 | How E2a4-D1 is built ([K1]). The tracker asks its attitude source how old the newest sample is at the frame's `t_cap` (`attitude_age_ms`, the [F3] term; `VehicleState` already had it). Below 0, a newer sample exists: the frame is used as before. Above `attitude_hold_max_ms`, the frame is dropped. "Newest" is the newest sample the companion holds when the frame arrives, so the result depends on arrival order; replay follows the record order and drops the same frames ([R3], fast test). The key is an int in ms, 0 or more; at `attitude_bound_ms` or above the rule never acts, because [G1] drops those frames first. Two counters, and a frame is in one only: `degraded_dropped` (no sample within `attitude_bound_ms`, [G1], E2a4-F3) and `hold_dropped` (inside that bound, newest sample held longer than the limit). The companion warns for each with its own count, at most once per 5 s each; the harness `run.json` has both. `AttitudeSource` and guidance get what they got before. Left as they were, because the decision does not name them: a frame older than the oldest stored sample holds that sample up to `attitude_bound_ms` (the first frames after the link comes up; E2a4-F14); a frame that arrives after a gap has closed and lies within `attitude_bound_ms` of one end of it is interpolated across the whole gap. Test note: the E2a-4 degraded-frame test keeps its frames and every assertion and sets the limit to `attitude_bound_ms`, because it pins [G1] alone. No test was deleted | Chosen |
| E2a4-F18 | Recordings made with the world-angle tracker before E2a4-D1 (2026-11-28, PR #10 up to this change) do not replay: `meta.config.tracker` has no `attitude_hold_max_ms`, and the read fails with an error that names the key. This is the E2a4-F11 rule (every tracker key is required), kept because it needs no code. To replay such a recording, check out the commit in its scorecard's `versions.git`. Reading a missing key as "no limit" would replay them; not built | Chosen |
| E2a4-F19 | The 30 ms default cuts the false rate of E2a4-F15 but does not remove it. Fast fixture (K test): the vehicle turns at 45 deg/s past a static balloon, noise-free boxes at 60 fps, and the FC frames stop for 220 ms, at each of the five ways the gap can fall against the frame times. Rule off (limit 100): the rate reaches 0.59 to 0.66 rad/s and the balloon gets a new id, 5 of 5. Limit 30: the rule drops 4 or 5 frames per gap; the rate reaches 0.12 to 0.24 rad/s; the id is kept in 4 of 5. Reason: a sample held 30 ms in that turn is 1.35 deg (24 px) off, and one or two such frames are still used. The same fixture with other limits (a scratch sweep, not a committed test): 20 ms gives at most 0.16 rad/s and keeps the id 5 of 5; 10 ms at most 0.07 rad/s; 0 ms no false rate. The default stays 30, as E2a4-D1 says. A lower limit is a tuning question for probe seeds. 20 ms is one `ATTITUDE` period at the 50 Hz of [F2]: a frame that arrives with no latency while one `ATTITUDE` is late would then be dropped. Closed 2026-11-29 by E2a4-D2: the default stays 30 (data: E2a4-F22) | Finding |
| E2a4-F20 | SITL results for E2a4-D1 on a quiet machine (2026-11-28, commit 329c369, `--speedup 2 --jobs 4`). The machine is a 4-CPU Linux x86-64 cloud machine: no Docker, no Rosetta, no other job. Probes P1-P7, probe seeds 0-2: 8 of 21 pass (P5 3 of 3, P6 2 of 3, P7 3 of 3, P1 to P4 0 of 12). That is the count of E2a4-F8, before the rule. All 21 recordings replay exactly ([R3]). Of 64 204 detection frames the rule dropped 24 (`hold_dropped`) and [G1] dropped 8 (`degraded_dropped`). In the 10 runs with no `ATTITUDE` gap over 50 ms (25 719 frames) the rule dropped 0 frames. That is the target the decision names. The other 11 runs each have 1 to 4 gaps of 52 to 220 ms; there the rule dropped 0 to 4 frames per run (24 of 38 485). Gaps are counted after the 50 Hz stream starts. Forced gap: S4 on probe seeds 0-2, whose FC-link blackout stops `ATTITUDE` for 3.0 s. 3 of 3 pass and replay; per run the rule dropped 4 or 5 frames and [G1] dropped 173 or 174. Short `ATTITUDE` gaps also occur on a quiet native machine: 11 of these 21 runs and 36 of the 70 gate runs (E2a4-F21) have one over 50 ms. Their cause was not looked for. This row replaces the earlier result from a loaded engine (commit 28429ff: 6 of 21 pass, 286 frames dropped, gaps up to 1660 ms), which was not comparable. Not done: no limit other than 30 ms was flown (E2a4-F19; E2a4-F22 has the offline data) | Finding |
| E2a4-F21 | E1 gate on the branch that holds B-D5, B-D7 and E2a4-D1 (commit 329c369, 2026-11-28, `--jobs 4 --speedup 2`, the quiet machine of E2a4-F20): 70 of 70 green, both repeats, and every recording replays. S2 p95 miss 0.145 m in both repeats (E2a4-F16: 0.149 m). S1 hold p95, worst: 0.358 m. S6 lock retention, minimum: 1.00. Wall time 801 s. The rule of E2a4-D1 dropped 68 of 175 828 detection frames (S1 7, S2 21, S3 4, S4 32, S5 4, S6 0; at most 8 in one run). In the 34 runs with no `ATTITUDE` gap over 50 ms it dropped 0 of 85 114 frames. The harness tick was at most 128 ms late. The gate does not exercise the B-D5 failsafe (B-F36) | Finding |
| E2a4-F22 | Probe-seed data for `attitude_hold_max_ms` (E2a4-F19). Offline, 2026-11-28, on the recordings of commit 329c369: 21 probe runs (P1-P7) and 3 S4 runs on probe seeds, `--speedup 2 --jobs 4`, quiet machine (E2a4-F20). Method: the core is driven over each recording in record order with an instrumented tracker. With limit 30 it reproduces every `track` record and both drop counters of all 24 runs. Other limits are open loop: the vehicle flew with limit 30. Cost: in the 10 probe runs with no `ATTITUDE` gap over 50 ms (25 719 frames) 99.98 % of the frames lie between two samples; 3 frames use a held sample, the oldest 10 ms. A limit of 10 or more drops 0 of them, limit 5 drops 2, limit 0 drops 3. In the 11 runs with gaps of 52 to 220 ms (38 485 frames) the rule drops 50, 44, 40, 35, 32, 28, 24 frames at limits 0, 5, 10, 15, 20, 25, 30. S4, 3 runs: 18, 16, 16, 16, 13, 13, 13. The 20 ms worry of E2a4-F19 did not occur: frames arrive 28 ms after capture (the harness camera latency), so limit 20 drops a frame only when two `ATTITUDE` receive times lie more than 48 ms apart. A model of the same runs with frames arriving at capture time gives 146 of 25 719 dropped at limit 20, 4 at 25, 2 at 30. Benefit: no limit from 0 to 100 changes a track id, a track death or a mission transition in any of the 24 runs. Of 14 stalls in the probe runs, 5 fall on a confirmed track and one of those on a turn (P7 seed 661260170, 115 ms, 27 deg/s, ENGAGED). There the false line-of-sight rate reaches 0.35 rad/s at limits 0 to 20, 0.30 at 25 and 30, and 0.25 with the rule off. The reference is the same tracker fed the recorded `ATTITUDE` by `time_boot_ms`; the balloon's world position and the FC's own position give a true rate of 0.004 rad/s. The limit does not help there. The first sample stored after the stall carries an attitude 95 ms older than its receive stamp, and the 3 frames after the stall are interpolated with it, up to 1.68 deg (29 px) off. The rule does not see such frames (E2a4-F17, E1-F8). With samples indexed by `time_boot_ms` (a what-if, not built) the same stall gives 0.02, 0.03, 0.09, 0.25 rad/s at limits 0, 20, 30, 100. Over all probe frames the held frames a limit lets through are off by at most 0.14, 0.76, 0.90, 0.90, 1.36, 3.91 deg at limits 5, 10, 20, 25, 30, 100. Frames between two samples are off by up to 5.3 deg after a stall (5 frames over 0.5 deg), at any limit. So the probe data do not separate 30 from 20: 20 costs 8 more frames in 64 204, none in runs without stalls, and shows no gain as built. The default stays 30. Limits: open loop, SITL only, harness stalls and not link losses, one stall with a turn, camera latency 28 ms, nothing Measured | Finding |
| E2a4-D2 | Samuel, 2026-11-29 ("yes" to the question "Tracker limit 30 ms or 20 ms", recommendation "keep 30 ms"; closes the tuning question of E2a4-F19): `attitude_hold_max_ms` stays 30 ms. The number stays Provisional. Data: E2a4-F22, the 21 probe runs and 3 S4 runs on probe seeds, replayed offline at other limits (open loop: the vehicle flew with limit 30). Cost of 20: 32 dropped frames against 24 in the 11 probe runs with `ATTITUDE` gaps, 8 more in 64 204 frames; none in the 10 runs without a gap over 50 ms; S4 the same at both limits (13). Benefit of 20: none seen. No limit from 0 to 100 changes a track id, a track death or a mission transition in any of the 24 runs. On the one stall that falls on a turn the false line-of-sight rate is 0.35 rad/s at limit 20 and 0.30 at limit 30. The fast fixture of E2a4-F19 favours 20 (at most 0.16 against 0.24 rad/s; the id kept in 5 of 5 against 4 of 5); the probe runs do not show that gain. Two things stay open. (1) The late-stamped `ATTITUDE` samples after a stall: the first sample stored after a stall carries an attitude older than its receive stamp (95 ms in the stall of E2a4-F22), the frames interpolated with it are up to 1.68 deg off, and the rule does not see them (E2a4-F17, E1-F8). No limit helps there. Indexing the samples by `time_boot_ms` is a what-if of E2a4-F22, not built. To be decided at the E2b boundary. (2) The camera latency on hardware: in the harness a frame arrives 28 ms after capture, and that is why limit 20 costs so little in these runs. With frames arriving at capture time the model of E2a4-F22 drops 146 of 25 719 frames at limit 20 and 2 at 30. The latency of the real camera is to be noted at the bench before the limit goes down. No clause and no code changes: [K1] says 30 ms, and the default in the code is 30 (`TrackerConfig.attitude_hold_max_ms` in `v2/src/skyweave2/drone/tracker.py`) | Chosen (Provisional) |

### 11.6 E2a-5 width rate and time to contact (2026-11-28)

Work item E2a-5 of `PHASE_E2_BRIEF.md` implements V-D9. The PR that adds
this block edits [P2], [K1], [R2], [R3], §9 and §10, and adds [P2c] and
[G2a]. The tracker publishes the width rate. The companion core computes
time to contact and cross-checks it against the size range. E2a publishes and logs:
guidance laws, the commit gate, the terminal segment and gate scenes S1-S6
do not change, and nothing reads `tau` to steer. The tracker's constants are
the E1 numbers; nothing was tuned. Numbers are Provisional; none is
Measured. Rows E2a5-F1 to E2a5-F6 were written before the code.

| ID | Item | Label |
| --- | --- | --- |
| E2a5-F1 | Track packet field ([P2], [P2c]): `dw`, px/s, the rate state of the [K1] width filter. The name follows `du` and `dv`. It is one optional field with no all-or-none rule: it does not depend on the `los` fields. Any finite value is valid. No height rate is published: V-D9 names the width, and [G2] reads the width. New golden `track_dw.json` (the `track_los` packet plus `dw`); the `track.json` and `track_los.json` goldens keep their bytes | Chosen |
| E2a5-F2 | `tau` is computed on the companion side from `w` and `dw` ([G2a]). It is not a packet field. Reasons: V-D9 asks only for the width rate on the packet; a `tau` field would repeat two fields that the packet already carries; the limits of validity (edge margin, `tau_max_s`) are thresholds of the reader, and E2b will tune them, so they do not belong in the tracker's recorded constants; any reader of a recording gets the same value. The code is one function in `guidance.py` | Chosen |
| E2a5-F3 | When `tau` is defined ([G2a]). "Grows": `dw > 0` and `w / dw <= tau_max_s` (4.0 s). The growth limit is relative to the width because the detector's size noise is relative. Hand estimate, made before any run: with the E1 size-filter constants at 60 fps the steady rate noise is about 2.4 px/s per px of width noise, so 3 % size noise (the harness's Provisional detector noise) gives a `dw` noise of about 7 % of `w` per second, and a box that does not grow passes a 4 s limit by noise in about 0.03 % of packets. "Not clipped": the packet's raw box lies at least `tau_edge_margin_px` (8 px) inside the frame on all four sides. The box is the packet's own (`u`, `v_px`, `w`, `h`), so a reader needs nothing else. 8 px is about three times the filtered edge noise of a 400 px box under that noise. `state = confirmed` only. Undefined means absent (`None` in code), never a number | Chosen (numbers Provisional) |
| E2a5-F4 | The cross-check needs a speed, because `tau` is a time and the size range is a distance. V-D9 does not say which. Chosen: the vehicle's own speed along the line of sight, from the FC's `LOCAL_POSITION_NED` velocity. It is the only speed on board that does not depend on `W`. A static target is assumed. The check runs on engaged-track packets in `ENGAGED` only: that is where guidance uses the size range ([G3], [G9]); in `TOUCH` guidance takes no tracker input ([G5]). `rho = r / (v_c * tau)` estimates the factor by which the primed `W` is wrong. Mismatch outside `[1 / tau_ratio_max, tau_ratio_max]` with `tau_ratio_max` 2.0; checked only when `v_c >= tau_vc_min` (0.5 m/s). The band is wide on purpose: by the hand estimate of E2a5-F3 the noise in `rho` is about 25 % at `tau` 3.5 s. Log: counters `tau_checked` and `tau_mismatch` and the geometric mean `tau_ratio_gmean` on the companion core, a rate-limited warning, and `run.json`. A counter, not an event: an event would change the `mission_state` records of every run, the gate's too. The four constants are not in `meta.config`, because no recorded stream depends on them; so every older recording still reads. Corrected after review (E2a5-F14): the check now compares the depth `Z` with the speed along the optical axis, not the range with the speed along the line of sight | Chosen (numbers Provisional) |
| E2a5-F5 | Gate fixture and its tolerance, declared before the first run of the fixture. Fixture: the E1 camera (`c3_forward`, `f` 1000 px), a level vehicle that flies north at a constant 2.5 m/s (the §9 `v_max`) straight at a static balloon at its own height, from 12 m away, noise-free boxes from the synthetic camera at 60 fps, through the real tracker. Truth: `tau_true` = the true camera depth divided by 2.5 m/s. Declared tolerance: on every packet with `tau_true` between 1.0 s and 3.5 s, `tau` is defined and `0 <= tau - tau_true <= 0.5 s`. The same holds for a 1.0 m and for a 0.3 m balloon (`tau` needs no `W`). Hand estimate behind the number, made before any run: the E1 width filter (process noise 200 px/s^2, 2 px measurement noise) is a constant-rate filter with a rate delay of about 0.14 s; the width of an approaching target grows faster and faster, so `dw` reads low and `tau` reads late by about twice that delay, 0.25 to 0.35 s, at every `tau` in the window. So the sign is declared too: `tau` is never early. The tolerance is a bound on this estimator as it is, not a statement that it is good enough for V-D5 | Chosen (number Provisional) |
| E2a5-F6 | [R3] and older recordings. The tracker's arithmetic does not change; only the packet gets one more field. A new tracker key `publish_dw` (bool, default true, always written to `meta.config.tracker`) says whether the tracker sends `dw`. A tracker object without the key reads as false ([R2]). So a recording made with the world-angle tracker before this change (E2a4-D1 to V-D9) replays to its own `track` records, unchanged. This is the [R2] camera precedent (a missing name reads as the E1 camera), not the E2a4-F11 rule: here the old behavior is exactly known and costs one line. The E2a4-F11 and E2a4-F18 refusals stay: every other tracker key is required. A fixture recorded with the code of commit 329c369 pins this | Chosen |
| E2a5-F7 | Gate fixture result (2026-11-28). The fixture of E2a5-F5 passed at its declared tolerance on its first run, for both balloon widths. Computed afterwards on the same simulated fixture (a scratch script, not a committed test): `tau` reads 0.262 to 0.267 s late at every true `tau` from 1.0 to 3.5 s, the same for 1.0 m and 0.3 m. The hand estimate was 0.25 to 0.35 s. Where `tau` stops on a noise-free approach to contact at 2.5 m/s: for a 1 m balloon the box clips first. With the E1 lens the last packet with a `tau` is at a true `tau` of 0.32 s (0.79 m) and reads 0.57 s. With the 100 deg lens it is at 0.25 s (0.62 m) and reads 0.50 s. For a 0.3 m target it is at 0.07 s and reads 0.28 s. So the reading never falls below 0.28 s. The V-D5 hand-off "`tau` below about 0.2 s" cannot fire on this estimator; for a 1 m balloon the frame-edge rule of V-D5 fires first in any case | Finding |
| E2a5-F8 | Noise (fast fixtures, 2026-11-28; the harness's Provisional detector noise: 1 px, 3 % size, 2 % misses). `tau` error on the gate approach over 20 seeds (scratch): at true `tau` 1.0 to 1.5 s the median is +0.27 s and 90 % of packets lie between +0.06 and +0.57 s; at 1.5 to 2.5 s between -0.17 and +1.00 s; at 2.5 to 3.5 s 20 % of packets have no `tau` (it reads above `tau_max_s`) and the rest lie between -0.70 and +0.90 s. A hovering vehicle 6 m from the balloon: 0.7 % of confirmed packets have a `tau`. The hand estimate of E2a5-F3 said 0.03 %; it was too low, and the cause was not looked into. Cross-check in the closed-loop approach fixture (G test; true width 1 m; checked, mismatches, `tau_ratio_gmean`). Noise-free: primed 1.0 m 146, 0, 0.90; 0.3 m 146, 146, 0.27; 1.5 m 146, 0, 1.35; 2.0 m 146, 0, 1.80; 3.0 m 146, 146, 2.70. With noise: 1.0 m 160, 3, 1.00; 0.3 m 160, 156, 0.30; 1.5 m 160, 22, 1.50; 2.0 m 160, 66, 2.01; 3.0 m 160, 159, 3.01. So the counter marks a width that is wrong by a factor 3 on nearly every packet, a factor 2 on 41 % of packets with noise and on none without (the lag of E2a5-F7 hides it), and a factor 1.5 on 14 %. On this fixture, which is head-on (the vehicle flies along the optical axis at a target on it), the mean ratio reads the true factor within 10 % and is the better sign. Off axis the first build was wrong (E2a5-F14). One number declared with the tests was wrong: under noise the mean ratio for the right width was 1.003, above the declared 1.0. The growth limit lets a packet in when noise makes its `tau` read short, and those packets have a high `rho`. The test then allowed up to 1.25 under noise. E2a5-F16 corrects this account (two assertions changed, not one) and the bound | Finding |
| E2a5-F9 | One closed-loop run on this change (S1, probe seed 3803085710, `--speedup 2`, 1 job, code of commit 3a72ea6, 2026-11-28): pass, and the recording replays exactly with `dw` on every track record. The world: a 1 m balloon, primed `W` 1.0 m (right), standoff 5 m, detector noise 1 px and 3 %. `run.json`: `tau_checked` 129, `tau_mismatch` 2, `tau_ratio_gmean` 1.12. Against the harness's truth (the true camera depth of each frame and its rate; dumped by a scratch wrapper, not by the harness): the vehicle closes at about 2.5 m/s from 19 m, the true `tau` falls to 2.74 s at 6.2 m, then the pursuit slows down. Of 1090 engaged-track packets in `ENGAGED`, 129 have a `tau`, and all 129 were checked. Frames with a true `tau` under 4 s: 124, of which 92 have a `tau`; its error has a median near 0 and lies between -1.08 and +0.93 s. True `tau` 4 to 6 s: 132 frames, 28 with a `tau`, each read short by 0.3 to 2.5 s (only packets that noise pushes under the 4 s limit get one). True `tau` above 6 s or not closing: 834 frames, 9 with a `tau`. In the hold at 5 m (499 packets) none has one; `dw` there has a standard deviation of 14 px/s at `w` 201 px, 7 % of `w` per second, as E2a5-F3 estimated. Both mismatches are false: they come at 19 m, where the true `tau` is 7.6 and 8.3 s and noise makes it read 3.9 and 3.6 s. So a right `W` can give a few mismatches at long range, and the companion would warn once. A second run of the same seed made with the code of commit 329c369 replays exactly under this code (E2a5-F6). Not run on this branch: the E1 gate and the probe batch. These counters are the first build's; E2a5-F17 has them recomputed with the corrected check | Finding |
| E2a5-F10 | The lag of E2a5-F7 and the noise of E2a5-F8 trade against each other through one constant, the [K1] size process noise (`size_rate_sigma_px_s2`, 200). A scratch sweep on the gate approach, nothing changed in the repo: at 200 the lag is 0.27 s and, under noise at a true `tau` of 1.0 to 1.5 s, 95 % of packets read at most 0.57 s late; at 500, 0.16 s and 0.80 s; at 1000, 0.11 s and 1.37 s; at 2000, 0.07 s and 1.55 s with 10 % of packets without a `tau`. No value gives a `tau` that is both prompt and quiet. The constant also shapes `w`, which [G2] and [G4] read, so it is not a `tau` knob. E2b needs another estimator if it steers or hands off on `tau`. Candidates, not built: filter `1 / w`, which is a straight line in time at a constant closing speed, so a constant-rate filter does not lag on it; a fit over a short window; the range rate from the FC velocity with the size range, checked by `tau` | Finding |
| E2a5-F11 | Edge cases logged, not built. (a) `tau` uses the raw `w` and `dw`. With a distorted lens the raw width changes as the box moves across the image, so `tau` is biased there; an undistorted width rate is not built (the coefficients are 0 until calibration). (b) The cross-check assumes a static target. A target that moves along the line of sight changes `rho` by the ratio of the vehicle's closing speed to the true one (P2's swaying balloon, any kite or plane). (c) The check takes the newest `LOCAL_POSITION_NED` velocity (10 Hz, up to 100 ms old), not the velocity at `t_cap`. (d) No minimum track age: the width rate of a track is unsettled in the first frames after it confirms. (e) [G2] and `tau` agree exactly only while the target's direction in the camera is steady. (True of the first build only; see E2a5-F22.) (f) After a clipped box comes back inside the frame, `dw` is wrong for about the filter's delay; no hold-off. (g) The clip test uses the packet's `u`, `v_px`, the filtered line of sight in the image, not the detection's own box. (h) `TOUCH` is not checked ([G5] reads no tracker input), so the closing pass, where `tau` is strongest, has no check yet. (i) The counters run from the start of the companion process, across trials; a new prime does not reset them. (j) The ground UI does not show `tau` or the counters; the companion's log and `run.json` do. Added after review: (k) `velocity_ned` has no age limit. If `LOCAL_POSITION_NED` stops while other FC frames keep the link up, the check goes on with the last speed it saw. (l) The companion warns on the first mismatch. With a right `W` under noise a few packets mismatch on most approaches (E2a5-F9; in the main session's E1 gate run on 88c3b3a, 172 of 13 127 checked packets over 70 runs, all with the right width), so the warning will come on most approaches. It says little until the rule looks at more than one packet. (m) `companiond.py` calls `_log_tau` outside `_guarded`, like the two older log helpers `_log_degraded` and `_log_hold`; an exception in any of the three would leave `_step` | Finding |
| E2a5-F12 | Tests. No test was deleted or weakened. New: P (the `dw` field, alone and with `los`; golden `track_dw.json`), K (the rate in px/s, its sign, coasting, the size floor; `publish_dw` off changes nothing else; the config key), R (the 329c369 fixture replays exactly; a new recording carries `dw` and replay compares it), G (`tau` and its absence; the growth and clip limits with mutation checks; the gate fixture; the clipped and the not-growing approach; the cross-check band and its conditions; a right and a wrong primed width through the real core; the check changes no record and can be made again from a recording), U (the companion's warning). Fast tier: 654 passed, the one known `test_s11_s12` fingerprint failure, 1 skipped (base: 623). Mutation checks run by hand, each caught: `dw` from the height filter; `tau` from the height; a sign error in the closing speed; the check outside `ENGAGED`; `rho` inverted. Not covered by a fast test: the `tau` block of `run.json` (seen in the one SITL run) | Finding |
| E2a5-F13 | Review finding, fixed: the log could drop outputs. The first build called the check inside the core's track handling with no guard. An exception there left `on_detection` before it returned, so the frame's track packets, FC requests and mission state packets were never handed to the caller. The reviewer showed it by injecting a raise on the commit packet of a touch trial: the tone request `TOUCH` and the mission state with the commit were lost. Moving the call behind guidance (commit 88c3b3a) did not help, and that commit's message is wrong where it says the packet "would already have been acted on": the mission had acted, but nothing was returned. One raise was reachable by input alone: a division by zero when `v_c * tau` underflows to 0 (it needs a `w_min_px` near 1e-320; not reachable with the default 4). Fix, two parts. The check skips a packet whose `v_c * tau` is not finite and above 0 ([G2a]). The core catches any exception of the check and counts it in `tau_errors`; it logs the first one. A caught failure changes no output and no record, and replay catches and counts the same ones, so [R3] is not touched | Finding |
| E2a5-F14 | Review finding, corrected: the cross-check of the first build was wrong for an off-axis target. It compared the range `r` with the speed along the line of sight, `rho = r / ((v_ned . los) * tau)`. But the box width follows the depth along the optical axis, `w = f W / Z`, so `tau = Z / (-dZ/dt)`. With `Z = r cos(theta)`, theta the angle off the axis: `1 / tau = (-dr/dt) / r + tan(theta) * d(theta)/dt`. The first build left the second term out. Flying along the line of sight keeps theta steady and the old `rho` was 1. Flying along the optical axis at a static target off it gives `tan(theta) * d(theta)/dt * r / (v . los) = tan^2(theta)`, so the old `rho` was `1 / cos^2(theta)` times the lag factor of E2a5-F7. Reviewer's runs (real tracker, noise-free, right `W`, static balloon, level vehicle north at 2.5 m/s), each reproduced here on commit 88c3b3a with the same numbers: E1 lens, 1 m balloon 3 m east: `rho` rises from 1.03 to 1.41 (18 to 39 deg off axis), mean 1.13, 0 mismatches of 136; 100 deg lens, 0.3 m balloon 5.6 m east: mean 1.53, 3 false mismatches of 108, from 48 deg off axis; 6.2 m east: mean 1.60, 6 of 96. `1 / cos^2` is 1.11 at 18 deg and 1.66 at 39 deg; times the lag factors 0.93 and 0.85 that is 1.03 and 1.41. With `cone_up` the target is 10 to 50 deg off the axis and the vehicle flies neither along the axis nor along the line of sight, so this error would have been the main term in E2b. Corrected in [G2a] and in the code: `rho = Z / ((v_ned . k) * tau)`, with `k` the optical axis in NED at `t_cap`. It needs the attitude at `t_cap` and no longer the packet's line of sight. It is exact for a static target and a steady attitude, wherever the target is in the image. What is left: while the vehicle turns, `Z` of an off-axis target changes by `r sin(theta)` times the turn rate without any closing, and neither form sees that (8 m away, 20 deg off axis, turning at 0.2 rad/s, closing at 2.5 m/s: about 20 %). For E2b: `tau` is a depth quantity. A range rate for PN from `tau` needs the `tan(theta) * d(theta)/dt` term, with the vehicle's own rotation in it. The pinhole width model itself is exact for a round target only when it is off axis across the measured width; along the width a sphere's box is wider by `1 / cos(theta)` | Finding |
| E2a5-F15 | For Samuel to ratify. V-D9 covers the width-rate field, `tau = w / dw`, "valid only while closing, and not once the box clips", and a logged cross-check of the size range. The clauses also hold content that V-D9 does not state and that rests on rows of this block alone. (1) [R2], [R3]: the tracker key `publish_dw`, and "a tracker object without it reads as false". This departs from the rule that every tracker key is required (E2a4-F11, E2a4-F18). (2) [G2a]: the speed source of the cross-check (the FC's `LOCAL_POSITION_NED` velocity along the optical axis), the static-target and steady-attitude assumptions, and the limit to engaged-track packets in `ENGAGED`. (3) [G2a]: validity limits beyond V-D9: `state = confirmed` only, the growth limit `tau_max_s`, and the 8 px edge margin taken on the packet's own box. (4) §9: the four new constants `tau_max_s` 4.0 s, `tau_edge_margin_px` 8 px, `tau_vc_min` 0.5 m/s, `tau_ratio_max` 2.0. (5) [G2a]: the log as counters outside every recorded stream, with its constants outside `meta.config`, and the `tau_errors` count (E2a5-F13). Until ratified these are Provisional choices of the implementing PR. Ratified 2026-11-29 by E2a5-D1 | Provisional |
| E2a5-F16 | Tests after review. (1) Commit 3a72ea6 changed two assertions of the closed-loop approach test, not one as its message and E2a5-F8 say. It raised the upper bound of the mean ratio for the right width under noise from the declared 1.0 to 1.25, and it removed `wrong.tau.ratio_gmean < 0.3`. Both declared numbers were wrong under noise for one cause (1.003 and 0.301; E2a5-F8). The 1.25 was far too loose: a 20 % bias passed. Now: over 41 noise seeds of the fixture (scratch run) the mean ratio for the right width is 1.014 with a standard deviation of 0.028, from 0.952 to 1.095. The noisy bound is 0.93 to 1.10 (three standard deviations), set after runs and marked so in the test. The removed bound is back: 0.3 noise-free, as declared (the run gives 0.270), and 0.33 under noise. The two runs check the same packets and `rho` is proportional to the primed width, so the wrong-width mean is exactly 0.3 times the other; the test says that this is no independent fact. (2) Over the same 41 seeds the right width mismatches on 1.6 % of checked packets on average, 7.2 % at most. The wrong width (0.3 m) mismatches on 96.5 % on average and on 89.2 % on one seed: the declared "at least 90 %" holds on the committed seed (97.5 %), not on every seed. (3) Two details that no test pinned (the reviewer's mutants passed the whole fast tier): the vertical clip test, because every clip case was a 200 x 200 px box; and the range against the depth in the ratio, because every case had the box at the image center. Cases with unequal width and height and an off-center hand case now pin them. (4) The test that the check is a log compared two recordings of a run that records no setpoints. It now flies a touch trial through its commit and compares every output of the core, setpoints included, between two checks; a third test does the same with a check that raises on every packet (E2a5-F13). It was renamed to say what it shows | Finding |
| E2a5-F17 | Numbers after the correction of E2a5-F14 (2026-11-28, fast fixtures and one recorded run; no new SITL run). The three off-axis approaches, noise-free, right `W`: E1 lens, 1 m balloon 3 m east: `rho` 0.93 to 0.85, mean 0.90, 0 mismatches of 136 (first build: 1.03 to 1.41, mean 1.13). 100 deg lens, 0.3 m balloon 5.6 m east: 0.93 to 0.88, mean 0.91, 0 of 108 (first build: mean 1.53, 3 mismatches). 6.2 m east: mean 0.92, 0 of 96 (first build: mean 1.60, 6 mismatches). What is left is the lag of E2a5-F7. The head-on numbers of E2a5-F8 do not change: there the optical axis is the line of sight. The S1 run of E2a5-F9, recomputed from its recording with the corrected check: `tau_checked` 129, `tau_mismatch` 2, `tau_ratio_gmean` 1.124 (first build: 1.119); its target lies a few degrees off the axis. The main session's E1 gate on commit 88c3b3a (70 of 70 green; `tau_checked` 13 127, `tau_mismatch` 172, all with the right width) used the first build's ratio; those counters can be made again from the gate's recordings with the corrected check, and that was not done here. The corrected check has not run in SITL (it has since: the gate of E2a5-F19 on f83f85f) | Finding |
| E2a5-F18 | Checks after review. Fast tier: 667 passed, the one known `test_s11_s12` fingerprint failure, 1 skipped. Mutants run by hand over the whole fast tier, each caught and then restored: the width taken for the vertical clip extent (4 new clip cases fail); the height taken for the horizontal one (4 new clip cases fail); the range in place of the depth in the ratio (3 tests fail); the line of sight in place of the optical axis (4 tests fail). The two tests of E2a5-F13 failed on the code before the fix: the underflow case with a division by zero, the failing-check case with the injected exception leaving the core. Not done: the E1 gate and the probe batch on the corrected code; a fast test of the `tau` block of `run.json`, which now also holds `tau_errors`; a guard around the three log helpers in `companiond.py` (E2a5-F11 m). The gate was run afterwards by the main session: E2a5-F19 | Finding |
| E2a5-F19 | E1 gate on this work (2026-11-28, `--jobs 4 --speedup 2`, the quiet machine of E2a4-F20), run two times. First build, commit 88c3b3a: 70 of 70 green, both repeats, every recording replays; S2 p95 miss 0.146 and 0.149 m; S6 lock retention, minimum, 1.00; `tau_checked` 13 127, `tau_mismatch` 172. After the review corrections (E2a5-F13, E2a5-F14), commit f83f85f: 70 of 70 green, both repeats, every recording replays; S2 p95 miss 0.146 m, worst repeat; S1 hold p95, worst, 0.370 m; S6 lock retention, minimum, 0.996; `tau_checked` 13 145, `tau_mismatch` 174, `tau_errors` 0. The gate primes the right width, so each mismatch is a false one: 1.3 % of the checked packets, with either formula (gate targets sit near the optical axis). The S6 minimum of 0.996 was 1.00 in the two other gate runs of the day (E2a4-F21 and the first run here); the cause was not looked for. These counts are a report. Nothing was tuned on them | Finding |
| E2a5-D1 | Samuel, 2026-11-29 ("yes" to the question "Accept the E2a-5 contract text that goes beyond V-D9 (finding E2a5-F15)?"; ratifies E2a5-F15): the five items of E2a5-F15 stand as the clauses state them. (1) [R2], [R3]: the tracker key `publish_dw`, and a tracker object without it reads as false. This departs from the rule that every tracker key is required (E2a4-F11, E2a4-F18). (2) [G2a]: the cross-check takes its speed from the FC's `LOCAL_POSITION_NED` velocity along the optical axis, assumes a static target and a steady attitude, and runs on engaged-track packets in `ENGAGED` only. (3) [G2a]: the validity limits beyond V-D9: `state = confirmed` only, the growth limit `tau_max_s`, and the 8 px edge margin taken on the packet's own box. (4) §9: the four constants `tau_max_s` 4.0 s, `tau_edge_margin_px` 8 px, `tau_vc_min` 0.5 m/s, `tau_ratio_max` 2.0. (5) [G2a]: the log as counters outside every recorded stream, with its constants outside `meta.config`, and the `tau_errors` count (E2a5-F13). The decision covers these five items and nothing else. Every label stays as the clauses and §9 carry it: the numbers stay Provisional, and nothing is Measured. This row changes no clause and no code | Chosen (numbers Provisional) |
| E2a5-F20 | Test gaps from the second review (2026-11-29). Four changed versions of the code passed the whole fast tier, so four details of [G2a] were pinned by no test. Each now fails exactly one test; each was run by hand over the fast tier and then restored. (a) The body's forward axis in place of the mount's optical axis: every check test used the `c3_forward` mount, where the two are the same. A hand case with `cone_up` pins it: level, velocity (0, 0, -2.5) m/s gives a closing speed of 2.5 m/s and `rho` 1; velocity (2.5, 0, 0) is not checked. (b) In `core.py`, the attitude at the stamp of the input in place of the one at `t_cap`: every run through the core had a constant attitude. An approach through the real core with a vehicle that yaws at 15 deg/s pins it: each sample's closing speed is 2.5 cos(yaw at `t_cap`) within 1e-5 m/s, and the attitude 8 ms later differs by more than ten times that on more than 60 packets. (c) A log line on every caught failure in place of the first one only: the failing-check test now counts the core's log records, one over more than 300 failures. (d) The depth from the raw width in place of the undistorted one: no check test had a distorted lens. One hand case with the `k1` = -0.3 placeholder pins it; it was small, so it was added. E2a5-F11 (a) stands as it is: `tau` itself still uses the raw `w` and `dw`. Fast tier after these: 694 passed, 1 skipped (base 87ada34: 691 passed, 1 skipped) | Finding |
| E2a5-F21 | One [G2a] sentence was not true of the code (second review, 2026-11-29). It said that a failure of the check is "counted (`tau_errors`, in the process log and in `run.json`)". The code counts it on the core, logs the first failure only (one error line with its traceback), and never logs the count. The harness writes the count to `run.json`; on the vehicle there is no `run.json`, so nothing there prints the count. The sentence now says exactly that. It is a wording correction to match the code; E2a5-D1 covers the counter itself, and no behaviour changed. The other choice was to report growth of `tau_errors` from `companiond`, as `_log_degraded` does for the tracker's counters, and to take the log call out of `core.py`. Not built: the first traceback is the useful part and it is logged; a count on the vehicle needs the core to keep the exception for `companiond` to print, a new log helper and a companion test, for a check that has not failed once (`tau_errors` 0 in the 70 gate runs of E2a5-F19). Logged for a boundary review: `core.py` is the pure-logic part ([C10], [R3]), and this is its only log call. A log line changes no output, so [R3] is not touched | Finding |
| E2a5-F22 | Corrections to earlier rows of this block (2026-11-29); the rows keep their text and get a pointer. E2a5-F11 (e) said that [G2] and `tau` agree exactly only while the target's direction in the camera is steady. That was true of the first build. With the corrected check (E2a5-F14) `rho` does not depend on where the target is in the image or on how its direction changes by the vehicle's travel; it needs a static target and a steady attitude. E2a5-F17 and E2a5-F18 said that the corrected check had not run in SITL and that the gate was not run; E2a5-F19 records the gate on commit f83f85f. E2a5-F7 used the word "Measured" for a number from a simulated fixture; it now says "Computed". Nothing in this block is Measured | Finding |
