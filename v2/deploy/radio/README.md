# SkyWeave radio: the transmitter side of the emergency stop (contract B-D13)

Decision B-D13 (Samuel, 2026-11-29): "One button pressed twice. Let's keep
controller + radio options in code so we can pivot, but for now just
Radiomaster pocket only."

This folder holds what a transmitter must send, and one transmitter that is
built to send it: the RadioMaster Pocket (EdgeTX, ExpressLRS).

**Status. Read this first.**

- The Pocket model file was **NOT loaded on a radio**.
- It was **NOT run in the EdgeTX simulator** (EdgeTX Companion).
- Every switch assignment, time and value is Provisional. Nothing is Measured.
- The bench procedure of section 8 is the first evidence. Do it with the
  propellers off before any flight with this model.
- The choice of the physical button and switches is the owner's (section 11).
- An independent review (2026-11-29) found faults in the press logic and in
  the model file. This version holds the fixes (contract findings B-F87 to
  B-F89). They were checked in an emulation of the EdgeTX logical switch
  code, which is our reading of the EdgeTX source. They were not checked on
  a radio (section 5.6).
- Decision B-D16 (Samuel, 2026-11-29, "for now"): a transmitter that starts
  with the arm switch high comes back in stage 1. It is built in the model,
  the contract and the Pocket file (section 3.5.1, contract finding B-F93).
  It was checked in the same emulation, not on a radio.
- Decision B-D17: the pilot's rules are one table, with the same words in
  each document (section 6, contract finding B-F94).

| File | What it is |
| --- | --- |
| `channel_contract.yaml` | The single source: channel numbers, roles, values, times and the pilot's rules (B-D17). Any transmitter must meet it |
| `estop_reference.py` | Our model of the press logic, in Python. It is not EdgeTX. It runs on no transmitter. It writes the test fixture |
| `pocket/model_skyweave_UNTESTED.yml` | The EdgeTX model file for the Pocket (EdgeTX 2.12.5) |
| `pocket/SW-UNTEST.txt` | The checklist that the radio shows when the model starts |
| `pocket/assignment.yaml` | Which Pocket control does what, and the logical switch numbers |
| `pocket/edgetx_keys.json`, `pocket/edgetx_keys.py` | The key names and enum spellings of EdgeTX 2.12.5, taken from its source, and the script that takes them |
| `../../tests/drone/test_f_radio_estop.py` | Fast tests: the contract against the FC file and the companion, the model's transitions and faults, the Pocket file against the contract |
| `../../tests/drone/fixtures/f_radio_estop_sequences.json` | Channel series for 30 named press sequences, for FC-side SITL tests |

A second transmitter gets its own folder beside `pocket/`. A variant that
puts the press logic in the FC gets its own folder too. Both keep
`channel_contract.yaml`, or change it with a decision row. No file moves.

## 1. The two stages

| Stage | What the pilot does | What the transmitter sends | What the FC does (B-D12, B-D10) |
| --- | --- | --- | --- |
| 1 | Press the stop button one time (a tap) and let go | Channel 7 high, latched | LAND mode: the vehicle lands where it is |
| 2 | After 2 s, and after the button was up for 0.3 s: press again and hold for 0.5 s | Channel 5 low, latched | The motors stop. The vehicle falls. The FC disarms 5 s later |
| 2, direct | Arm switch low, at any time | Channel 5 low | The same. This path does not pass through the press logic |
| 1, at a start (B-D16) | Nothing. The transmitter starts with the arm switch high | Channel 7 high from the first frame, latched | LAND, as in stage 1 |

The mode switch stays the normal abort (RTL). Stage 2 is the last resort.

## 2. The channel contract

Values are microseconds at the FC (`RC_CHANNELS`). "Low" is 1000, "centre"
is 1500, "high" is 2000. EdgeTX sends -100 %, 0 % and +100 % (988, 1500 and
2012 us). ExpressLRS carries a switch channel as a position and the receiver
puts out 1000, 1500 and 2000 us ("Wide" mode: 1507 us for the centre).

| Channel | Role | Low | Centre | High | FC parameter |
| --- | --- | --- | --- | --- | --- |
| 1 to 4 | Roll, pitch, throttle, yaw | Sticks | | | `RCMAP_*` 1, 2, 3, 4 |
| 5 | Arm switch and stage 2 | Motors stopped, no arming | Not used | Armed, or may arm | `RC5_OPTION` 165 |
| 6 | Flight mode | ALT_HOLD | GUIDED | RTL | `FLTMODE_CH` 6 |
| 7 | Stage 1 | No request | Not used | LAND | `RC7_OPTION` 18 |
| 8 | Approve | Rest | Not used | Approve | `RC8_OPTION` 0. The companion reads it at 1700 us ([F7]) |

Rules for any transmitter:

1. **Channel 5** is high only when the arm switch is high AND stage 2 is not
   latched. The arm switch low gives channel 5 low at once, whatever the
   press logic holds.
2. **Channel 7** goes high with the first press of the stop button and stays
   high while stage 1 is latched. It is also high from the first frame of a
   start with the arm switch high, and stage 1 is then latched (B-D16).
3. **Channel 6** is the mode switch alone. The stop logic never moves it
   (section 3.6 says why).
4. **Channel 8** is the approve switch alone.
5. A latch does not release when the button is released, when another
   control moves, or when the transmitter restarts later than 5 s after
   the latch changed.
6. A value stays inside its tolerance: 30 us for low and high, 8 us for the
   centre. ArduCopter reads an option channel as low below 1200 us and as
   high above 1800 us. It reads GUIDED only from 1491 to 1620 us.
7. On a link loss the receiver sends nothing to the FC. It must not send
   channel 5 low (B-F46).
8. **A start with the arm switch high latches stage 1** (B-D16;
   `stop_logic.stage_1_at_start_with_arm_high`). The rule acts from the start
   until the arm switch is low for the first time. It never sets stage 2. A
   start with the arm switch low is not changed by it.
9. **After a start the button starts again** (B-F93). The first press after
   a start never gives stage 2, whatever stage 1 came from: the start, the
   card, or that press. Press 2 needs a release after a press made since
   the start. The lockout counts from the latest of the stage 1 latch, the
   first press since the start, and the end of `start_settle_s`. A saved
   stage 2 latch and the arm switch path are as before.

Times (all Provisional; `stop_logic` in the contract file):

| Name | Value | Meaning |
| --- | --- | --- |
| `press_min_s` | 0.02 s | The shortest press that must latch stage 1 |
| `stage_1_latency_max_s` | 0.15 s | Press to a latched stage 1 at the transmitter. Channel 7 is high with the press itself |
| `stage_2_lockout_s` | 2.0 s | The button cannot give stage 2 before stage 1 is this old |
| `stage_2_release_min_s` | 0.3 s | The button must be up this long, with no break, before a press can be press 2. A shorter release makes no new press (finding B-F87) |
| `stage_2_hold_s` | 0.5 s | Press 2 must be down this long, with no break |
| `stage_2_latency_max_s` | 0.75 s | Start of a valid press 2 to channel 5 low |
| `reset_hold_s` | 6.0 s | Arm switch low, throttle low and button up, for this long, clears the latches |
| `latch_save_delay_s` | 5.0 s | A latch that is older than this survives a restart of the transmitter |
| `button_stuck_warn_s` | 5.0 s | The transmitter warns when the button is down this long |
| `start_settle_s` | 3.0 s | No timer of press 2 counts before this time after a start. It covers the fast ticks of the Pocket after a start (B-F95): it must be 2.9 s or more. The 3.0 s are the model's time. The radio counts 30 ticks, and the fast ticks make that shorter (section 3.5.1) |

## 3. The press logic as a state machine

### 3.1 States, inputs, outputs

Inputs: the stop button (down or up), the arm switch (low or high), the
throttle stick, and power-on. Outputs: channel 5, channel 7 and the
announcement.

| State | Channel 7 | Channel 5 | Announcement |
| --- | --- | --- | --- |
| IDLE | Low. High while the button is down | The arm switch | None |
| STAGE 1 (latched) | High | The arm switch | Voice "landing", tone, haptic, each 10 s |
| STAGE 2 (latched; stage 1 stays latched) | High | Low | Voice "motor off", siren tone, haptic, each 5 s |

| From | Event | To |
| --- | --- | --- |
| IDLE | The button goes down (a press of 0.02 s or more) | STAGE 1 |
| IDLE | Power-on with the button down | STAGE 1 |
| IDLE | A start with the arm switch high (B-D16) | STAGE 1 |
| STAGE 1 | A new press (the button was up for 0.3 s before it, after a press made since the start) that is down for 0.5 s with no break, and reaches the 0.5 s when the lockout is over (2.0 s after the latest of the latch, the first press since the start and the settle time) | STAGE 2 |
| STAGE 1 after a start | The first press since the start, of any length, also with contact breaks shorter than 0.3 s | STAGE 1 |
| STAGE 1 | Any press that reaches 0.5 s inside the 2.0 s, or is shorter than 0.5 s | STAGE 1 |
| STAGE 1 | The first press stays down, for any time, also with contact breaks shorter than 0.3 s | STAGE 1 |
| STAGE 1 | Taps with releases shorter than 0.3 s, however many and however long | STAGE 1 |
| STAGE 1, STAGE 2 | Arm switch low AND throttle below -90 % AND button up, all for 6.0 s | IDLE |
| STAGE 1, STAGE 2 | Button released, mode switch moved, arm switch moved for less than 6.0 s | No change |
| Any | Power-on, later than 5 s after the last latch change | The state before the power loss, and STAGE 1 at least if the arm switch is high |
| Any | The pilot switches the transmitter off and on | The state before, and STAGE 1 at least if the arm switch is high |
| STAGE 1 or 2 | Power loss sooner than 5 s after the latch change | The state before that change (section 3.5), and STAGE 1 at least if the arm switch is high |

The arm switch is not in this table. It acts on channel 5 directly in every
state. For the rule of B-D16 a model load and the menu "Reset flight" are a
start too (section 3.5.1).

### 3.2 Press 1: fast

Press 1 acts on the press, not on the release, and it needs no hold time.
Channel 7 is high in the next frame. The cost of an accidental touch is a
landing, which is the safe result. A press as short as 0.02 s latches: the
model stretches each press to a 0.3 s pulse, because EdgeTX reads a latch
input only each 0.1 s (section 5.2).

**Press 1 is a tap. Let go.** A button that stays down is still press 1 and
cannot give stage 2 (section 3.3). But it blocks the reset, and the release
that follows is what makes the next press a press 2.

One press is not latched (finding B-F89): a press that starts less than
0.1 s after the reset cleared the latches. Channel 7 is then high only
while the button is down. The reset needs the arm switch low for 6 s, so
this is a case on the ground. Press again.

Time from the press to the FC's LAND mode, from documents and SITL, not
Measured: the transmitter 0.01 s or less; the ExpressLRS link 0.014 to
0.16 s for channel 7 (section 9.3); the FC 0.2 to 0.3 s (it waits for a
stable switch for 0.2 s, B-F56). Together about 0.25 to 0.5 s.

### 3.3 Press 2: deliberate

The failure to prevent: a panic double tap, a tight grip, switch bounce or
hammering on the button turns a landing into a fall. Three rules prevent it:

1. **A new press.** Stage 2 needs a press that begins after a real release:
   stage 1 is latched and the button was up, with no break, for 0.3 s
   (`stage_2_release_min_s`). A shorter release makes no new press. So a
   first press that stays down gives stage 1 only, for any time, also when
   the contact opens for a moment. Fast taps are one press. A stuck button
   can never give stage 2.
2. **A hold time, 0.5 s.** The new press must be down for 0.5 s with no
   break. The radio reads the button each 10 ms for this, and each read
   with the button up starts the 0.5 s again. A tap is shorter than 0.3 s.
   Taps never reach 0.5 s, however many there are.
3. **A lockout, 2.0 s.** The hold of press 2 must end 2.0 s or more after
   stage 1 was latched. A pilot who presses hard two times in the first
   second and lets go gets a landing. The voice says "landing" inside the lockout, so
   the pilot knows the state before the button can stop the motors.

A hold that reaches its 0.5 s uses the press up, whatever it gave. So a
press that reaches its hold time inside the lockout gives nothing, also
when it stays down past the lockout, and also when the contact then opens
for a moment. Release for 0.3 s or more and press again.

One case is different (second review pass, B-F87). A second press starts
inside the lockout and stays down past it, and its contact opens for a
moment before its 0.5 s are complete. The break starts the 0.5 s again, so
the hold can end after the lockout, and that gives stage 2. Example: press
again 1.1 s after press 1 and hold, with one break of 20 ms 0.4 s into that
press. Stage 2 comes 2.2 s after press 1, in 10 of 10 phases of the tick
(reference model and the reviewer's emulation). With a clean contact the
same press gives nothing. A test states both results. The other rule, "a
break uses the press up", is not built: it is open point 8 of section 11.
So the pilot rule is load-bearing: **press 1 is a tap; let go.**

A contact break inside a valid press 2 does not lose the press. The 0.5 s
start again at the end of the break, and stage 2 comes that much later.

**After a start the button starts again** (contract finding B-F93). A start
is a power-on, a restart, a model load or "Reset flight". Stage 1 can be
latched at a start, by B-D16 or from the card, with no press made. Then the
first press after the start is still press 1: it gives no stage 2, for any
time, also with contact breaks. A release of 0.3 s after it makes a new
press, and the lockout counts from that first press. The pilot's words:
after a restart, the button starts again: tap = land, then let go, press
and hold = motor stop. One more time counts after a start: no timer of
press 2 counts before `start_settle_s` (3.0 s) after the start. It covers
the fast ticks of the Pocket at a start (section 3.5.1, B-F95).

**The tick decides inside two bands of 0.1 s.** The radio counts both times
on its 0.1 s tick, and a press is not in step with the tick.

| Time | Never | Always | Between |
| --- | --- | --- | --- |
| Release before press 2 | 0.31 s or shorter: no new press | 0.41 s or longer: a new press | The tick phase decides |
| Hold of press 2 | 0.51 s or shorter: no stage 2 | 0.61 s or longer: stage 2 | The tick phase decides |

The values are from the reference model, with a 10 ms step. So the rule for
the pilot is: **let go for half a second, then press and hold until the
siren.**

**What the review found (finding B-F87).** The logic before 2026-11-29
counted the hold on the 0.1 s tick only, with an EdgeTX "Edge" switch. A
release that fell between two ticks did not start the count again, and each
release that a tick saw made a new press. Rules 1 and 2 were false as they
stood then. Results over the 10 phases of the tick, the same in the
reference model and in an emulation of the EdgeTX file:

| Case | Stage 2 before | Stage 2 now |
| --- | --- | --- |
| One squeeze of 4 s, the contact opens for 100 ms 1.6 s after the press | 10 of 10 | 0 of 10 |
| The same with a break of 30 ms | 3 of 10 | 0 of 10 |
| One squeeze of 6 s, a break of 100 ms 3.0 s after the press | 10 of 10 | 0 of 10 |
| A tap; 3 s later taps of 90 ms with releases of 20 ms | 10 of 10 | 0 of 10 |
| A tap; 3 s later taps of 150 ms with releases of 50 ms | 5 of 10 | 0 of 10 |
| Hammering from press 1 for 5 s (taps of 90 or 150 ms, releases of 20 to 150 ms), then the last tap held | 10 of 10 (5 of 10 for 150 and 50 ms) | 0 of 10 |
| A second press that was used up inside the lockout and stays down, then a break of 100 ms | 10 of 10 | 0 of 10 |
| A tap; 3 s later a hold of 1 s | 10 of 10 | 10 of 10 |
| A tap; 3 s later a hold of 1.5 s with a break of 30 ms after 0.3 s | 10 of 10 | 10 of 10 |

**What is still possible.** A release of 0.3 to 0.4 s can count as a real
release. A pilot who presses, lets go for that long and holds again for
0.5 s, later than 2 s after press 1, gets stage 2. That is the gesture of
press 2, made fast. A contact break shorter than 10 ms can fall between two
reads of the button. Then two taps count as one hold. Not shown: what the
real button and the real radio do (section 8, steps A32 to A36).

Cost in reaction time: the button gives stage 2 at the earliest 2.1 to 2.2 s
after press 1 (with a press 2 that starts 1.4 to 1.5 s after press 1 and is
held). When the lockout is over, channel 5 goes low 0.61 to 0.70 s after the
start of press 2 (reference model). The FC adds 0.2 to 0.3 s. This is slow
on purpose, because the fast path exists: **the arm switch gives stage 2 at
once, at any time.** The arm switch does not pass through any of this
logic (section 3.4).

Option not chosen: a lockout with no hold time. A third panic tap after
2.0 s would stop the motors. Option not chosen: a hold time with no lockout.
Two long presses in the first second would stop the motors. Option not
chosen: a hold time that runs on through releases shorter than 0.3 s ("the
button counts as still down"). Fast taps that come after one real release
would then add up to a hold, and a tap of 0.3 s would count as a hold of
0.6 s.

### 3.4 The arm switch: a direct path

Channel 5 has one source that can make it high: the physical arm switch.
The stage 2 latch can only replace the value with "low". So:

- If the press logic is wrong or stuck, the arm switch still stops the
  motors.
- No fault of the press logic can arm the vehicle or start the motors.

Channel 7 also has a direct path: it is high while the button is down, with
no logical switch in that path. If the latch fails, holding the button
still lands the vehicle (the FC needs the channel high for 0.2 s). The
button must then stay down until the vehicle is on the ground. In SITL the
FC left LAND 0.5 s after channel 7 went low (FC README, section 12.5, rows
20 and 39).

### 3.5 Power-on, model load, and a transmitter that restarts in flight

At power-on the state is IDLE and channel 5 is the arm switch. With the
switch low, channel 5 is low and the FC is disarmed until the pilot arms.
With the switch high, stage 1 is latched since B-D16 (section 3.5.1).

The model does **not** force channel 5 low at power-on. A transmitter that
restarts in flight has the arm switch high. If it came back with channel 5
low, the FC would stop the motors 0.3 s after the link returns (B-F59), and
the vehicle would fall. A transmitter cannot know whether it restarted in
flight. So the safe state after a restart is: **channel 5 follows the arm
switch, and the latches are as they were.** Since B-D16 one more part: with
the arm switch high, the transmitter comes back in stage 1 at least.

The model produces that state (in flight, the arm switch high):

| Before the restart | During (no frames) | After the restart, before B-D16 | After the restart, now |
| --- | --- | --- | --- |
| IDLE in flight | The FC flies RTL (radio failsafe) | IDLE, channel 5 high. The FC stays in RTL | **STAGE 1**, channel 7 high, channel 5 high |
| STAGE 1, latched for more than 5 s | The FC continues the landing (FC side, `FS_OPTIONS` bit 3) | STAGE 1, channel 7 high. The landing continues | The same |
| STAGE 2, latched for more than 5 s | The motors are stopped | STAGE 2, channel 5 low | The same |
| STAGE 1, latched for less than 5 s | The FC continues the landing | IDLE, channel 7 low | **STAGE 1**, channel 7 high |
| STAGE 2, latched for less than 5 s | The motors are stopped | IDLE, channel 5 high, channel 7 low | **STAGE 1**, channel 5 high, channel 7 high |

Section 3.5.1 gives what the FC gets in each case.

How: the two latches are EdgeTX "sticky" switches with the "persist" option.
EdgeTX writes their state into the model file on the SD card 5 s after a
change, and at once when the pilot switches the radio off. At the next
start it sets them again (section 5.2). The 5 s start again with each
other change that EdgeTX saves, for example a trim button or the second
latch. The write itself takes time too. So 5 s is the shortest time, not
the longest.

One more case follows from this (finding B-F89). Until the write, the card
holds the state of the last write, and that can be older than the last
change. Example: both latches are on the card. The reset clears them. A
press or a trim step comes inside the next 5 s, and the transmitter loses
power inside 5 s after that. The card still holds both latches, and the
transmitter comes back with channel 5 low. A fast test holds this case in
the reference model. It is logged, not built around. The pilot's rule is
in section 6: after the "tada" tone, wait 5 s more.

**A latch that is not on the card yet.** If the transmitter loses power or
restarts by itself less than 5 s after press 1, the latch is not on the
card. Before B-D16 the transmitter came back IDLE with channel 7 low.
ArduCopter then left LAND and went to the mode of the mode switch: GUIDED
if the switch is at centre (section 9.4). The FC side ran this case on SITL
with the sequence `tx_restart_stage_1_lost` as it was then (section 10,
point 3; FC README, section 12.5, row 23). The landing continued in the
link loss. 0.48 s after the link was back with channel 7 low the FC was in
GUIDED, and the vehicle hovered. A new press gave LAND again after 0.28 s.

Since B-D16 the transmitter comes back in stage 1 when the arm switch is
high, and that is always so in flight. Channel 7 is high in the first frame
(section 3.5.1). A restart with the arm switch low still comes back IDLE
with channel 7 low. Then the motors are stopped by the switch already.

The same 5 s rule holds for stage 2: a restart sooner than 5 s after stage 2
comes back with channel 5 high again, inside or after the FC's 5 s disarm
time. Since B-D16 it comes back in stage 1, not idle: channel 7 is high
too. This needs a transmitter fault in a 5 s window after a deliberate
stage 2. It is logged, not built around.

**A lost stage 2 latch can start the motors again.** The FC side ran this
case on SITL after the review (contract finding B-F84; FC README, section
12.5, rows 64 to 66, and section 12.9, point 14). Stage 2 from the button
in a GUIDED hover, then the frames stop, then the link is back with channel
5 high and channel 7 low:

| Link back after the motor stop | What the FC did (SITL, 2 runs each) |
| --- | --- |
| 2 s, and 4 s | The motors started again 0.28 to 0.30 s after the link was back. The FC was still armed, and in RTL from the radio failsafe, so it tried to fly |
| 7 s | The motors stayed stopped. The FC had disarmed 5.0 s after the stop, and channel 5 high did not arm it |

So the vehicle has fallen, and its propellers can turn again on the ground.
Stage 2 from the arm switch is not affected: the switch itself holds
channel 5 low, with or without a latch. The pilot's rule is in section 6:
**after stage 2 from the button, also set the arm switch to disarmed.**
B-D16 does not close this case: channel 5 still comes back high. What it
changes is channel 7 (section 3.5.1).

Not known: the time that a Pocket needs from its restart to the first frame
at the receiver. It is the EdgeTX start, the two warnings, the checklist
and the ExpressLRS link. If that time is above 5 s, this case cannot occur
after a power loss. It is a bench value (section 8, steps A24 and B17). A
restart by the watchdog skips the splash and the checks (section 9.2), so
it is the shortest one. Its time is not known, and no bench step makes one.

The FC's SITL results for a channel 5 that goes high again with no link
loss are in the FC README, section 12.1. Before the FC has disarmed, the
motors start again after 0.24 s. After the disarm in flight the channel
does not arm (seen in GUIDED, and in ALT_HOLD with the throttle stick at
centre).

Two more limits, from the EdgeTX source:

- After a restart by its watchdog, EdgeTX writes nothing to the SD card
  until the next normal start. A latch that is set after such a restart is
  not saved.
- After a power loss the Pocket stays off until the pilot holds the power
  button. It then starts in the normal way and shows three screens before
  it sends anything: the throttle warning, the switch warning (the throttle
  is not low and the arm switch is down) and the checklist. A key skips
  each warning. RTN leaves the checklist. Three key presses in all, and RTN
  works for each. Moving the arm switch up to satisfy the warning is a
  motor stop when the link returns.
- The checklist was a list with tick boxes before the review (finding
  B-F88). EdgeTX does not let RTN leave that form: the pilot had to press
  ENTER for each line, about 6 times, and one line said "SD up (arm LOW)".
  It is plain text now. Its first three lines say "IN FLIGHT: press RTN",
  "and move NO switch." and " = LAND" (B-D16).
- Alerts of the radio itself can come too: sound off, the clock battery, a
  full SD card. They are not part of the model file. A key skips each.

Power-on with the arm switch high on the ground: channel 5 is high from the
first frame. EdgeTX shows a switch warning before it sends anything, but the
pilot can skip it with a key. In SITL the FC then armed in ALT_HOLD, 0.3 s
after the link was back, when it had seen channel 5 low before (section 10,
point 5; FC README, section 12.5, row 43). This is a hazard on the ground.
Since B-D16 channel 7 is high in that first frame too (section 3.5.1).

#### 3.5.1 A start with the arm switch high (decision B-D16)

Samuel, 2026-11-29: "a transmitter that restarts comes back? yeah sure for
now". The rule: at the transmitter's start, if the arm switch is high,
stage 1 is latched. Channel 7 is high from the first frame and stays high
until the normal reset. Channel 5 follows the arm switch as before. A start
with the arm switch low is as before. Saved latches are as before. The
option is Provisional: the bench decides if it stays.

How the logic does it. The transmitter remembers "the arm switch was low
since the start". At a start this memory is empty. While it is empty and
the arm switch is high, channel 7 is high and the stage 1 latch is set on
the next tick (0.1 s or less). The first time the arm switch is low, the
memory is set, and it stays set until the next start. So the rule acts once
per start at most, and only before the arm switch was low. The Pocket file
does this with three plain logical switches (section 5.2: L15, L16 and
L17). EdgeTX has no "at start" source, but it sets every logical switch to
false at a start, and a switch that reads its own state holds itself.

What a start is for this rule. Every event that sets the logical switches
back (`flightReset` in EdgeTX): a power-on, a restart by the watchdog, a
model load and the menu "Reset flight". The logic starts after the
start-up screens: EdgeTX runs the throttle warning, the switch warning and
the checklist before it starts the mixer (`edgetx.cpp`, `edgeTxInit`;
`tasks.cpp`, `menusTask`). So the arm switch counts where it is when the
last screen is left.

| Case | The transmitter before B-D16 | The transmitter now | What the FC gets now | Series |
| --- | --- | --- | --- | --- |
| A restart in normal flight (no stage active) | Idle. Channel 5 high, channel 7 low. The FC stayed in RTL (row 25) | Stage 1. Channel 5 high, channel 7 high in the first frame | Channel 7 was low before the loss and is high after it. That is a LAND request. The FC half is shown with a hand-made frame: LAND 0.32 s after the link was back (B-F74). **Each restart in flight ends in a landing.** This series is not run | `tx_restart_idle` |
| A restart less than 5 s after press 1 (the case it is for) | Idle. Channel 7 low. The FC left LAND for GUIDED (row 23) | Stage 1. Channel 7 high in the first frame | Channel 7 high before and after the loss: no change. The FC does not leave LAND for channel 7 (a reading of `RC_Channel_Copter.cpp`; not run) | `tx_restart_stage_1_lost`, `tx_watchdog_restart_stage_1` |
| A restart after stage 1 was saved | Stage 1 from the card | The same | The same as before (row 24) | `tx_restart_stage_1_kept`, `tx_off_and_on_stage_1` |
| A restart less than 5 s after stage 2 from the button (B-F84) | Idle. Channel 5 high, channel 7 low | Stage 1, not stage 2. Channel 5 high, channel 7 high | Channel 5 high again, as before: the motor stop ends. Channel 7 high before and after the loss: the FC stays in LAND instead of going to the mode of the mode switch. Whether the motors start again in LAND, and what the vehicle does then, is not shown | `tx_restart_stage_2_lost` |
| The same, with the arm switch set to disarmed after the siren (the pilot's rule) | Idle. Channel 5 low, channel 7 low | The same: a start with the arm switch low is not stage 1 | Channel 5 low: the motors stay stopped. Channel 7 low where it was high: the FC leaves LAND for the mode of the mode switch, disarmed. Not run | `tx_restart_stage_2_lost_arm_low` |
| Power-on on the ground with the arm switch high | Idle. Channel 5 high, channel 7 low. The FC armed in ALT_HOLD (row 43) | Stage 1. Channel 5 high and channel 7 high in the first frame | Two changes at once: channel 5 to high (arm) and channel 7 to high (LAND). The FC reads the option channels in channel order, 5 before 7, each after 0.2 s. Not shown: whether it arms before it takes LAND, and what it does on the ground in LAND. This case may still arm the FC | `power_on_arm_high` |
| Power-on with the arm switch low | Idle | The same | The same | `power_on_arm_low` |
| The start-up screens | Throttle warning, switch warning, checklist | The same screens. In flight: move no switch and press RTN on each. The arm switch stays high, so stage 1 comes. SD up to satisfy the warning is a motor stop, and the rule then does not act | | |
| The reset after such a start | | The normal reset: arm switch low, throttle low, button up, 6 s. The arm switch high after that latches nothing until the next start | Channel 7 low at the reset: the FC goes to the mode of the mode switch | `power_on_arm_high_then_reset` |
| A restart by the watchdog | Idle, or the latches from the card | The same as a power-on: stage 1 with the arm switch high. EdgeTX reads the model from the card at that start too (section 9.2). It skips the screens and sends at once. It writes nothing to the card after such a restart, so this latch is not saved | As the first two rows | `tx_watchdog_restart_stage_1` (a gap of 0.3 s, a guess) |

What it does not do:

- It never sets stage 2, and it never puts channel 5 low. The arm switch
  path to stage 2 does not pass through it. Fast tests hold both.
- A start with the arm switch low never latches stage 1 by this rule. A
  fast test holds it for an arm switch that goes high 10 ms after the start.

What it changes for the button. Nothing for stage 2: after a start the
button starts again (section 3.3). The first press after the restart is
press 1, so a hold right after a restart gives no stage 2, as before
B-D16. The series `tx_restart_stage_1_lost` shows it: its press 4 s after
the restart is held for 1 s, and channel 5 stays high. A first version of
B-D16 on this branch made that hold a press 2. It was changed before the
merge (contract finding B-F93).

One more limit, from the EdgeTX source (contract finding B-F95, not
checked on a radio). At a start the 0.1 s tick of the logical switches can
run once in each 10 ms cycle: at most 28 ticks come in the first 0.28 s.
The first mixer cycle adds the 10 ms clock since boot, cut to 8 bits, to
the tick counter (`mixer.cpp`, `doMixerPeriodicUpdates`: `lastTMR` starts
at 0). So each delay and duration can be up to about 2.4 s shorter at a
start. For press 2 this is closed by the settle time: no timer of press 2
counts before L19, a delay of 30 ticks, and its 30th tick always comes
after the fast ticks. In the emulation, over all 256 boot values, stage 2
from the button came no sooner than 2.56 s after a start, and no sooner
than 2.0 s after the first press since the start. The reference model,
which has no fast ticks, gives no stage 2 sooner than 5.01 s after a start
(3.0 s settle time and 2.0 s lockout). The reset at power-on can still
come after 3.7 s instead of 6.0 s, on the ground. That holds for every
start and is logged, not built around.

### 3.6 Options not chosen for the "latch lost" case

**The logic also moves channel 6 while stage 1 is active.** Rejected.
ArduCopter acts on the mode channel when its position changes: it sets the
mode of the new position. So a move of channel 6 is a mode command that
competes with LAND. The FC reads the mode channel in its fast loop and the
option channels 10 times each second, both with a 0.2 s wait, and
ExpressLRS sends channel 6 and channel 7 in different packets. Which one
the FC takes last is a race. If the mode change comes last, the vehicle
leaves LAND with channel 7 still high. And after a restart the override is
lost together with the latch, so it does not help in the case it was meant
for. Channel 6 stays the plain mode switch. That also keeps a second,
independent control for the pilot.

Note, 2026-11-29, after the merge with the FC side. The race above is a
reading of the source. It was not run. The paragraph does not say which
mode the moved channel 6 would select, and the baseline has no LAND
position on the mode channel. The FC side ran one form of the idea on SITL:
a LAND slot on the mode channel (`FLTMODE5` 9, 1621 to 1749 us, not in the
baseline) that the transmitter selects together with channel 7. With both
channels changed in one frame the FC went to LAND with no race, because
both ask for the same mode. It stayed in LAND when channel 7 alone went low
(2 runs; FC README, section 12.9, point 4; contract findings B-F69 and
B-F66). The second reason stands on both sides: after a restart both
channels come back together, so the slot does not help there, and the pilot
loses the mode switch while stage 1 is on. The option stays rejected and
not built (B-F78).

Note, 2026-11-29, later (contract finding B-F85; FC README, section 12.5,
row 67). The FC side then sent the two channels at different times: channel
6 to the LAND slot and channel 7 high, 14, 60 and 160 ms apart, in both
orders, 2 runs for each gap. Each time the FC made one mode change, to
LAND, and no other mode came between. So SITL does not support the race
reason of the first paragraph. A real ExpressLRS link was not used: not
shown. The restart reason stands, and the option stays rejected.

**A restart with the arm switch high comes back as STAGE 1.** Built since
decision B-D16 (Samuel, "for now"; section 3.5.1). It covers the 5 s gap.
The costs written here before stand, and Samuel accepted them for now: it
changes RTL into a landing after every restart in normal flight, it leaves
the pilot one hold from stage 2 with no press made, and it adds logic that
must be right at power-on.

**Channel 5 low after power-on until the arm switch was low one time.**
Rejected. It is the usual ground protection, and in flight it is a fall
(section 3.5).

### 3.7 Reset: how the latches clear

The latches clear when all three hold for 6.0 s: arm switch low, throttle
stick below -90 %, button up. Nothing else clears them, except the EdgeTX
menu "Reset flight" (section 5.5). A model load does not clear a latch
that is on the card. On the radio the reset can come 0.1 s later than in
the reference model: when the throttle is the last of the three, and at
power-on (section 5.2). By our reading of the EdgeTX source it can also
come up to about 2.4 s sooner when its conditions hold from a start
(section 3.5.1, B-F95). That is a case on the ground.

Why they cannot clear by accident in the air: the arm switch low is the
motor stop itself. The reset time (6.0 s) is above the FC's disarm time
after a stop (5.0 s, half of `DISARM_DELAY`). So a latch can clear only
after the FC has disarmed, and a disarmed FC does not arm again in the air
from the switch (B-F57; one case there is not tested). A fast test ties the
6.0 s to `DISARM_DELAY` in the FC file.

To fly again: mode switch to ALT_HOLD first, then arm switch low, throttle
low, hands off the button, wait for the "tada" tone (6 s). Then follow the
FC README, section 12.3. The mode switch comes first because the reset puts
the FC back in the mode of the mode switch. In SITL that was GUIDED with
the switch at centre (FC README, section 12.5, rows 42 and 44).

### 3.8 Feedback and pre-flight checks

| Event | Voice | Tone | Haptic | Repeat |
| --- | --- | --- | --- | --- |
| STAGE 1 | "landing" (`landin.wav`) | Warning 1 | Pattern 1 | Each 10 s |
| STAGE 2 | "motor off" (`motoff.wav`) | Siren | Pattern 3 | Each 5 s |
| Button down for 5 s | None | Alarm | None | Each 3 s |
| Latches cleared | None | Tada | None | One time |

The tones are built into EdgeTX and need no file. The two voice files are
in the standard EdgeTX English sound pack (`SOUNDS/en/`). The channel
monitor shows the state too: channel 7 high is stage 1, channel 5 low with
the arm switch high is stage 2.

Pre-flight, at each model start, before the radio sends anything:

- Throttle warning: the throttle must be low.
- Switch warning: arm switch, mode switch and approve switch must be up
  (low). EdgeTX cannot put a momentary button in this warning.
- The checklist `SW-UNTEST.txt`, as plain text. RTN leaves it. It has no
  boxes to tick: a list with boxes blocks a restart in flight (section
  3.5).

After the start:

- A latch that was saved is set again. The voice says "landing" or "motor
  off".
- With the arm switch high, stage 1 is latched (B-D16). The voice says
  "landing". On the ground: arm switch up, then the reset runs by itself
  after 6 s with the throttle low. The FC is then in LAND (not armable) or has the motor stop active.
  The pilot must not fly until the reset has run. With the switches at their
  pre-flight positions the reset runs by itself after 6 s.
- A button that is stuck down gives stage 1 at once, blocks the reset, and
  gives the alarm tone after 5 s. The pilot must not fly with it.

The FC does not enforce the two "must not fly" lines for stage 1. In SITL,
with channel 7 high and the FC in LAND, a move of the mode switch took the
FC out of LAND. It could then be armed, and it flew with channel 7 still
high (FC README, section 12.5, rows 40, 41 and 52). The voice, the alarm
tone and the reset are the protection. With stage 2 latched, channel 5 is
low. The arm switch then cannot arm, and the FC refuses a MAVLink arm and
the yaw stick (FC README, section 12.1).

## 4. The Pocket: controls and assignment

Controls (sources in section 9.1):

| EdgeTX name | Type | Where |
| --- | --- | --- |
| SA | 2 positions, stays ("self locking"), with an LED | Top, left shoulder, outer |
| SB | 3 positions | Top, left shoulder, inner |
| SC | 3 positions | Top, right shoulder, inner |
| SD | 2 positions, stays, with an LED | Top, right shoulder, outer |
| SE | Momentary push button | Back, under a shoulder, for an index finger. EdgeTX lists it on the left side. Not confirmed on a radio |
| S1 | Dial (potentiometer) | Back, under the other shoulder |
| Trims, SYS, RTN, PAGE, TELE, MDL, roller | Buttons on the front | Thumbs must leave the sticks to reach them |

The fastest control with both thumbs on the sticks is SE: the index finger
rests on it and squeezes. It is the only momentary button, and "one button
pressed twice" needs a button. The shoulder switches are next: one finger
move each.

Proposed assignment (`pocket/assignment.yaml`):

| Control | Job | Channel | Why |
| --- | --- | --- | --- |
| SE | Stop button | 7 (and 5 through the latch) | The only momentary button. Fastest to reach |
| SD | Arm switch. Up is low | 5 | 2 positions and it stays, as B-D10 needs. It is on the other hand than SE (if SE is on the left): one hand or finger that fails does not take both stop paths. Its LED shows the position |
| SC | Mode switch. Up ALT_HOLD, centre GUIDED, down RTL | 6 | 3 positions. Beside the arm switch: the RTL abort and the direct motor stop are on the same hand, the stop button on the other |
| SA | Approve switch. Up is low | 8 | 2 positions. Far from the arm switch, so an approve is not mistaken for it |
| SB, S1 | Not used | None | No mix line reads them |

Known weak point: SA and SE are on the same side. A finger that goes for
the approve switch can touch the stop button. The result is a landing.

## 5. The Pocket model file, line by line

`pocket/model_skyweave_UNTESTED.yml`, written for EdgeTX 2.12.5 (the latest
stable release, 2026-10-17). The file holds no comments: the EdgeTX reader
has no comment handling. The model name `SW-UNTEST` is the mark inside the
file. Rename the model after the bench procedure has passed, and rename the
checklist file with it.

### 5.1 Header and settings

| Key | Value | Meaning |
| --- | --- | --- |
| `semver` | 2.12.5 | The version the file is written for. EdgeTX does not read this key |
| `header.name` | SW-UNTEST | Model name. The checklist file has the same name |
| `header.modelId.0.val` | 0 | The ExpressLRS "Receiver" number (model match). Set it to the number of the vehicle's receiver (section 7) |
| `noGlobalFunctions` | 1 | The old key for "no global functions". EdgeTX turns it into `radioGFDisabled` OFF when the model loads, in code that its source marks for removal |
| `radioGFDisabled` | OFF | The radio's global functions do not act in this model. A global function could override a channel. This is the key that EdgeTX reads |
| `modelSFDisabled` | ON | The special functions of this model (the voices, tones and haptics of section 5.4) run whatever the radio setting says. `ON` means "enabled" here: the value is the model's choice for the feature, and the key name is misleading. With `GLOBAL` they run only when the radio setting allows them (finding B-F88) |
| `disableThrottleWarning` | 0 | Throttle warning on |
| `displayChecklist`, `checklistInteractive` | 1, 0 | Show `SW-UNTEST.txt` at model start, as plain text. RTN (the EXIT key) leaves it. With 1 for the second key, lines that begin with `=` are boxes, ENTER ticks them one by one, and RTN does nothing (finding B-F88) |
| `thrTraceSrc` | Thr | The throttle warning watches the throttle stick |
| `switchWarning` | SA up, SC up, SD up | The switch warning |
| `jitterFilter` | OFF | ADC filter off, as ExpressLRS recommends with a flight controller |
| `moduleData.0` | `TYPE_CROSSFIRE`, 16 channels | Internal ExpressLRS module (CRSF) |
| `moduleData.0.mod.crsf.crsfArmingMode` | 0 | "Arm using CH5": ExpressLRS takes channel 5 from the mixer. With 1 ("Switch") it would take it from a switch, and stage 2 would not reach the FC |
| `moduleData.1` | `TYPE_NONE` | No external module |
| Other keys | 0 | EdgeTX defaults |

### 5.2 Logical switches

EdgeTX facts that the design uses (source: EdgeTX 2.12.5, `switches.cpp`,
`mixer.cpp`, `tasks/mixer_task.cpp`, `storage/storage_common.cpp`,
`storage/storage.h`; section 9.2):

- The logical switches are worked out once each 10 ms: in the first mixer
  cycle after the 10 ms clock moved, not in each mixer cycle. They are
  worked out in number order. A switch that reads a higher number reads the
  value of the pass before.
- The 0.1 s tick comes after that pass, in the same mixer cycle. Sticky
  switches read their inputs on the tick only, and every delay and duration
  counts ticks. A press shorter than 0.1 s between two ticks would be
  missed by a sticky switch. So L1 stretches each press.
- A sticky switch is set by a change of V1 from off to on, and cleared by a
  change of V2 from off to on. A level does nothing. It keeps one "last
  value" bit for the input it watches: V1 while it is off, V2 while it is
  on. On the first tick after a change that bit still holds the other
  input's value. An input that is already on at that tick is not seen as a
  change (section 3.2).
- "Duration" makes a switch true for that time from the moment its
  condition becomes true, then false, also when the condition stays true.
  The switch stays true for that time also when the condition goes false.
- "Delay" makes a switch true after its condition was true for that time
  without a break. The condition is read each 10 ms, and one read that is
  false starts the delay again. The delay counts ticks. For an input that
  is not in step with the tick, a delay of N is over after N-1 to N tenths
  of a second.
- An "AND switch" that is off makes the switch false and starts its delay
  again. A duration that runs already goes on. For a sticky switch the AND
  switch only hides the output.
- EdgeTX stores the state of every sticky switch in the model (`lsState`)
  and marks the model for saving at each change. It writes the model file
  5 s after the last such mark of any kind (Pocket: no backup RAM). With
  `lsPersist` 1 it sets the switch from `lsState` when the model loads.
- The file uses no "Edge" switch. An Edge switch counts its hold time on
  the tick only. A release between two ticks does not start the count
  again (finding B-F87).
- At a start EdgeTX sets every logical switch to false (`flightReset`,
  `logicalSwitchesReset`). Only sticky switches with `lsPersist` 1 are set
  again from the card (`logicalSwitchesInit`). A plain switch keeps no state
  over a start. The mixer, and with it the first pass of the logical
  switches, starts after the start-up screens (`edgeTxInit`, `menusTask`).
- At a start the first mixer cycle adds the 10 ms clock since boot, cut to 8
  bits, to the counter of the 0.1 s tick. The tick then runs in each 10 ms
  cycle until the counter is below 10: at most 28 ticks in the first
  0.28 s, and the 29th at 0.36 s (`mixer.cpp`, `doMixerPeriodicUpdates`;
  B-F95). In 1 boot of 256 the
  first cycle has no 10 ms step: it works out no logical switch, and its
  frame has every logical switch false.

Positions: `SE2` is "SE down" (button pressed), `SD0` is "SD up" (arm
switch low). `!` means "not". Times are in tenths of a second.

| No. | Name in this document | Function | `def` | Options | Meaning |
| --- | --- | --- | --- | --- | --- |
| L1 | Press | AND | `SE2,NONE` | duration 3 | One pulse of 0.2 to 0.3 s for each press, however short or long the press is |
| L2 | Stage 1 | Sticky | `L17,L5` | persist | Set by a press, or by a start with the arm switch high (L17). Cleared by the reset |
| L3 | Window | AND | `L20,NONE` | delay 20 | L20 has been true for 2.0 s: the lockout, from the latest of the latch, the first press since the start and the settle time |
| L4 | Press 2 | AND | `L12,L14` | AND switch L3, duration 1 | The hold pulse of a new press, with the window open. The duration keeps it true up to the next tick, where L6 reads it |
| L5 | Reset | AND | `SD0,!SE2` | AND switch L7, delay 60 | Arm switch low and button up and throttle low, for 6.0 s |
| L6 | Stage 2 | Sticky | `L4,L5` | persist | Set by press 2. Cleared by the reset |
| L7 | Throttle low | a<x | `Thr,-90` | None | The throttle stick is below -90 % |
| L8 | Landing | AND | `L2,!L6` | None | Stage 1 and not stage 2: for the "landing" voice |
| L9 | Stuck | AND | `SE2,NONE` | delay 50 | The button has been down for 5.0 s |
| L10 | Idle | AND | `!L2,!L6` | None | No latch: for the "tada" tone |
| L11 | Keep | AND | `L2,!L12` | None | Stage 1 is latched and there was no hold pulse in the pass before. While it is false, L14 is false |
| L12 | Hold | AND | `SE2,NONE` | delay 6, duration 1 | The button has been down with no break for 0.5 to 0.6 s: one pulse of 0.1 s. A press that stays down gives one pulse |
| L13 | Release | AND | `!SE2,L20` | delay 4 | L20 is true and the button has been up with no break for 0.3 to 0.4 s |
| L14 | New press | OR | `L13,L14` | AND switch L11 | Set by L13. It then holds itself through its own state, until L11 goes false: a hold pulse, or the end of stage 1 |
| L15 | Arm low seen | OR | `SD0,L15` | None | The arm switch was low since the start. Set by SD0, then it holds itself. Only a start clears it (B-D16) |
| L16 | Start high | AND | `!SD0,!L15` | None | The arm switch is high and was not low since the start (B-D16) |
| L17 | Set 1 | OR | `L1,L16` | None | What sets stage 1: the press pulse, or a start with the arm switch high |
| L18 | Pressed | OR | `SE2,L18` | None | The button was down since the start. It holds itself. Only a start clears it (B-F93) |
| L19 | Settled | OR | `SD0,!SD0` | delay 30 | Always true, 30 ticks after the start: 3.0 s in the model, and sooner on the radio by the fast ticks (section 3.5.1). Its 30th tick always comes after the fast ticks of a start (B-F95) |
| L20 | Ready | AND | `L2,L18` | AND switch L19 | Stage 1, a press since the start, and the settle time over. Only L3 and L13 read it |

`NONE` as the second input of an AND counts as true.

How press 2 runs (finding B-F87). The pilot lets go in stage 1: L13 comes
true after 0.3 to 0.4 s and sets L14. The pilot presses and holds: L12
gives its pulse 0.5 to 0.6 s later. In the next pass L4 reads L12 and L14
together and, with L3 true, starts its own pulse. In that same pass L11
goes false and ends L14: the press is used up. On the next tick L6 reads
L4 and latches stage 2. With L3 false, L4 stays false and the press is used
up all the same.

**L11 must have a lower number than L12.** L11 then reads the hold pulse
one pass late, and L4 has one pass in which L12 and L14 are both true. With
the two numbers exchanged L14 ends in the pass in which L12 comes true, and
the button never gives stage 2 (emulation: 0 of 10 phases). That fault is
on the safe side, and a fast test holds the order.

How a start with the arm switch high runs (B-D16). At a start L15 and L16
are false. In the first pass L15 reads SD0: with the arm switch low it is
true, and L16 is false. With the arm switch high L15 stays false, and L16
and L17 are true. The mix line `Start` puts channel 7 high in that first
frame. On the next tick L2 sees L17 go from off to on and latches (its
"last value" bit is 0 after a start). The first pass with SD0 sets L15, and
L15 then holds itself, so L16 is false until the next start. The order of
L15 and L16 does not matter: in the emulation the file with the two
numbers exchanged gave the same results in 300 of 300 runs. L15, L16 and
L17 are plain switches, so they do not mark the model for saving (B-F89).
Only L2 does, when it latches.

How the button starts again after a start (B-F93). L3 and L13 read L20
in place of L2. At a start L18 and L19 are false. So with stage 1 latched
at the start, by B-D16 or from the card, L20 stays false until the first
press. That press sets L18, and its hold pulse finds no new press (L14):
it is used up. The release after it counts only from then on, and the
lockout counts from the latest of the latch, the first press and L19. L19
is a delay of 30 ticks: at most 28 ticks come fast after a start, so the
release and the lockout always count at the normal rate. In a flight that
began in the normal way, L18 is set by press 1 itself, so press 2 works as
before. L3 and L13 read L20 one pass late (L20 has the higher number). The
model does the same. That one pass changed no value of the named series.

L14 is a plain switch and not a sticky switch, for two reasons. A sticky
switch reads its inputs only on the tick. And each change of a sticky
switch marks the model for saving, which would start the 5 s save delay of
the two latches again.

Differences between the reference model and the EdgeTX file that are known
(finding B-F89):

- The reset can come 0.1 s later on the radio. L5 reads L7 (throttle low)
  one pass late, because L7 has the higher number. When the throttle is
  the last of the three reset conditions, or at power-on, the delay of L5
  starts 10 ms later and can miss one tick. The radio is the later one, so
  the 6.0 s stay the shortest time.
- The model saves a latch 5.00 s after the first frame that shows the
  change, and each latch change starts the 5 s again. On the radio a trim
  step starts them again too, and the write to the card takes time.

### 5.3 Mixes

EdgeTX works out the lines of a channel from top to bottom. A line with a
switch that is off is skipped. A "Replace" line that is on throws away the
result of the lines above it (source: `mixer.cpp`). `MAX` is a fixed
source of +100 %.

| Channel | Line | Source | Weight | Switch | Type | Meaning |
| --- | --- | --- | --- | --- | --- | --- |
| 1 to 4 | `Roll`, `Pitch`, `Thr`, `Yaw` | Inputs I0 to I3 (Ail, Ele, Thr, Rud) | 100 | None | Add | Sticks, order AETR |
| 5 | `Arm` | SD | 100 | None | Add | SD up -100 % (low), SD down +100 % (high) |
| 5 | `Stop2` | MAX | -100 | L6 | Replace | Stage 2: low, whatever the switch says |
| 6 | `Mode` | SC | 100 | None | Add | Up -100 %, centre 0 %, down +100 % |
| 7 | `NoLand` | MAX | -100 | None | Add | Rest: low |
| 7 | `Button` | MAX | 100 | SE2 | Replace | High while the button is down. No logical switch |
| 7 | `Press` | MAX | 100 | L1 | Replace | High during the press pulse: no gap between the button and the latch |
| 7 | `Land` | MAX | 100 | L2 | Replace | High while stage 1 is latched |
| 7 | `Start` | MAX | 100 | L16 | Replace | High from the first frame of a start with the arm switch high, before L2 latches (B-D16) |
| 8 | `Apprv` | SA | 100 | None | Add | Up low, down high |

No special function overrides a channel. Output limits are the defaults
(-100 % to +100 %, centre 1500 us).

### 5.4 Special functions

| No. | Switch | Function | `def` | Meaning |
| --- | --- | --- | --- | --- |
| SF1 | L8 | Play Track | `landin,1,10` | Voice "landing", on, each 10 s |
| SF2 | L8 | Play Sound | `Wrn1,1,10` | Tone |
| SF3 | L8 | Haptic | `1,1,10` | Pattern 1 |
| SF4 | L6 | Play Track | `motoff,1,5` | Voice "motor off", each 5 s |
| SF5 | L6 | Play Sound | `Sirn,1,5` | Siren |
| SF6 | L6 | Haptic | `3,1,5` | Pattern 3 |
| SF7 | L9 | Play Sound | `Alrm,1,3` | Button stuck |
| SF8 | L10 | Play Sound | `Tada,1,!1x` | Latches cleared. `!1x`: one time, and not at model start |

EdgeTX runs these functions only when special functions are enabled for the
model (`mixer.cpp`, `evalMixes`: `modelSFEnabled()`). The radio has a
setting that turns the feature off for every model that says `GLOBAL`. The
file says `modelSFDisabled` ON, so the voices do not depend on that setting
(finding B-F88).

### 5.5 What clears the latches besides the reset

- The EdgeTX menu "Reset flight" (and "Reset flight" of a special
  function) sets every logical switch back. Do not use it in the air.
  Since B-D16 it is a start for the rule: with the arm switch high, stage 1
  is latched again at once, and stage 2 is cleared.
- Editing L2 or L6 on the radio.

A model load does not clear a latch that is on the card (finding B-F89).
At a load EdgeTX sets every logical switch back and then sets the sticky
switches with "persist" from the saved state (`storage_common.cpp`,
`postModelLoad`: `flightReset`, then `logicalSwitchesInit(false)`). So this
model comes back as it was saved, also after another model was loaded in
between. A latch that is not on the card yet is lost in a power loss only.

### 5.6 How far the file is validated

Checked, by `test_f_radio_estop.py` (fast tier):

- Every key of the file is a key of EdgeTX 2.12.5's model table for 128x64
  radios, at the same place. Every enum value is spelled as in that table.
  The table is `pocket/edgetx_keys.json`. `pocket/edgetx_keys.py` took it
  from `yaml_datastructs_128x64.cpp` and `yaml_datastructs_funcs.cpp` of the
  EdgeTX tag `v2.12.5` (commit `0ebe2e9`).
- Each `def` string has the form that the EdgeTX reader takes for that
  function, and each tone name is in EdgeTX's list.
- The wiring: which switch sets and clears each latch, which lines write
  channels 5 and 7, the times against the contract, the switches of press
  2 and their order. The switches of B-D16: what each one reads, and that
  only L17 and the `Start` line of channel 7 read them (no path to stage 2
  or to channel 5). The switches of the restart of the button (L18 to L20):
  what each one reads, that only L3 and L13 read L20, and that the settle
  delay is the contract's time and 29 ticks or more.
- In each logical switch and each special function `func` is written
  before `def`. The EdgeTX reader parses `def` with the function it has
  read so far (`r_logicSw`, `r_customFn`).
- The checklist is not interactive, its first lines are the ones for a
  pilot in flight, and each line fits the screen (21 columns).
- The file is plain YAML, in the layout of a model file from the EdgeTX SD
  card templates (2 spaces, a list for mixes and inputs, numbered maps for
  the rest).

Checked by hand, with scratch scripts that are not in the repo
(2026-11-29, findings B-F87 and B-F89): the file against the reference
model, in an emulation of the EdgeTX 2.12.5 logical switch code. The
emulation is written from `switches.cpp`, `mixer.cpp` and
`tasks/mixer_task.cpp` of the tag `v2.12.5`. It reads the model file,
works the logical switches out each 10 ms in number order, runs the 0.1 s
tick after that, and makes channels 5 and 7 from the mix lines.

- The 26 named series, with the events moved over the 10 phases of the
  tick: the same values at the same times, but for one reset that comes
  0.1 s later in the emulation (`reset_on_the_ground`, one phase; section
  5.2). Since B-D16: the 30 named series, the same result (section 12).
- The cases of section 3.3, over the 10 phases: the same count in the
  model and in the emulation, before and after the change.
- Random series of presses, arm switch moves, throttle moves, power losses
  and switch-offs: section 12 has the counts.

What that check cannot show. The emulation is our reading of the source,
by the same people who wrote the model. It has no hardware: no real
button with its bounce, no real read of the switch, no mixer cycle other
than 10 ms, no SD card write. It does not run the EdgeTX reader, so it
cannot show that the radio takes the file. It has no sounds, no screens
and no start-up checks.

Not checked, and only a radio or the simulator can show it:

- That the radio's own YAML reader takes the file as written.
- That each `def` string means what section 5.2 says (the reader's result).
- Which physical position EdgeTX calls "up" for SD, SC and SA, and that the
  pressed button is `SE2`.
- The real timing, the sounds, the haptic, the persist behaviour, the
  start-up checks.
- Everything behind the transmitter: ExpressLRS, the receiver, the FC.

## 6. The pilot's procedure

### 6.1 The rules, stage by stage (decision B-D17)

Samuel, 2026-11-29: "we should keep rules simple in phases for 2 and
consistent across all". So the pilot's rules for the stop are one table.
Its single source is `pilot_rules` in `channel_contract.yaml`. The table at
the start of the FC README section 12.3 holds the same words. The checklist
`SW-UNTEST.txt` holds a short form of each rule, from the same list. A fast
test fails when a document no longer holds a rule's words.

| Stage | Do | Result |
| --- | --- | --- |
| In flight | Tap the stop button and let go | Stage 1: the vehicle lands |
| Stage 1 | Move no other switch | The vehicle keeps landing |
| Stage 1 | Let go, then press and hold the stop button, 2 s or more after the tap | Stage 2: the motors stop |
| Any stage | Arm switch to disarmed | The motors stop at once |
| Stage 2 from the button | Also set the arm switch to disarmed | The motors stay stopped after a transmitter restart |
| Transmitter restart in flight | Move no switch. Press RTN on each screen. The button starts again: tap = land, then let go, press and hold = motor stop | Stage 1: the vehicle lands (B-D16). The first press never stops the motors |
| On the ground, after a stop | Mode switch to ALT_HOLD, arm switch to disarmed, throttle low, hands off the button. Wait for the tone (6 s), then 5 s more | The stop is cleared (the reset) |

"Land again" from the button is not a rule. Decision B-D17 defers it
(section 11, point 7).

### 6.2 Notes to the rules

These notes say why, and what the pilot sees. They add no rule.

- **The tap.** The voice says "landing". The vehicle lands where it is. The
  sticks still move it sideways (FC side: LAND mode). A press that stays
  down is still the tap: it cannot give stage 2, but it blocks the reset
  (section 3.3).
- **Move no other switch.** A move of the mode switch makes the FC leave
  LAND for the new mode, and the next hold of the button is still stage 2
  (section 10, point 4). The button is not "another switch": the next rule
  says what it does.
- **Press and hold.** Only if the vehicle must come down now. Hold until the
  siren sounds (0.5 s). The button must have been up for half a second
  before this press. If no siren comes: let go for half a second and hold
  again, or use the arm switch. The vehicle falls.
- **Arm switch to disarmed** is SD up. It needs no wait and does not pass
  through the press logic.
- **After stage 2 from the button.** A transmitter that restarts in the
  first 5 s after stage 2 loses the latch. Channel 5 then comes back high,
  and the FC starts the motors again when it is not disarmed yet (section
  3.5; B-F84). With the switch up, channel 5 is low without the latch.
- **A transmitter restart in flight.** The radio sends nothing until three
  screens are gone: the throttle warning, the switch warning and the
  checklist. Press RTN for each, three times in all. Do not put the
  switches where the warning asks: SD up is a motor stop when the link
  returns (B-F59). Leave the throttle stick where it is. When the link is
  back the voice says "landing": the vehicle lands, also when no stop was
  active before (B-D16, section 3.5.1). The button starts again: the first
  press is the tap, also when it is held (section 3.3).
- **The reset.** The mode switch comes first. With the mode switch still at
  centre the reset puts the FC back in GUIDED (FC README, section 12.3).
  After the "tada" tone, wait 5 s more and touch no trim and no button: the
  radio writes the cleared state to its card only then (section 3.5).

**Before power.** Transmitter on first. Arm switch (SD) up. Mode switch
(SC) up. Approve switch (SA) up. Throttle low. Read the checklist and leave
it with RTN. Listen: no "landing" and no "motor off". If one of them plays,
wait 6 s for the "tada" tone. Then connect the vehicle's battery (FC README,
section 12.3).

**Do not** use "Reset flight" in the air. **Do not** fly this vehicle from
a different model memory.

## 7. How to load the model

1. Check the EdgeTX version: SYS, then page to "Version". The file is
   written for 2.12.5. A version before 2.12 is not known to keep sticky
   switches over a restart (section 9.2).
2. Make a backup of the SD card.
3. Connect the Pocket by USB as storage. In `MODELS/`, find a free name
   `modelNN.yml` (two digits). Copy `model_skyweave_UNTESTED.yml` there
   under that name. EdgeTX lists every `model*.yml` file in the folder at
   the next start.
4. Copy `SW-UNTEST.txt` into `MODELS/`.
5. Check that `SOUNDS/en/landin.wav` and `SOUNDS/en/motoff.wav` are on the
   card (the EdgeTX English sound pack).
6. Eject, restart, select the model `SW-UNTEST`.
7. MDL, page "Setup": "Internal RF" must show CRSF. Set "Receiver" to the
   number of the vehicle's receiver. "Arm using" must show "CH5".
8. SYS, "ExpressLRS" tool: read the packet rate, the switch mode and "Model
   Match". Recommended: 250 Hz, Hybrid or Wide, Model Match on with a number
   that no other model uses. Then only this model can fly this vehicle.
9. Do the bench procedure.

An alternative with less risk for the format: load the file in EdgeTX
Companion 2.12.5, look at it in the simulator, and write it to the radio
from there.

## 8. Bench procedure (propellers off)

The propellers are off for every step. Mission Planner is on USB at the FC,
with the "Radio Calibration" screen (the FC's RC input) and the Messages
tab. On the radio, the channel monitor is the page after the main view.
Write the result of each step down. A step passes only when every part of
its pass line is seen. Each step that fails stops the procedure.

Part A needs the transmitter only. Parts B and C need the vehicle's FC and
receiver with power.

### Part A: the transmitter alone

| Step | Do | Pass line |
| --- | --- | --- |
| A1 | Find SE, SA, SB, SC, SD on the radio. In the hardware page (SYS, "Hardware"), move each one | SE shows as a momentary button, SA and SD with 2 positions, SB and SC with 3. Note on which side SE is |
| A2 | SD up, SC up, SA up, throttle low. Select the model. On the checklist press ENTER, then RTN | No switch warning. No throttle warning. The checklist shows as plain text with no boxes. Its first line is "IN FLIGHT: press RTN". ENTER does nothing. RTN leaves it, and the main view shows. No voice plays in the next 15 s |
| A3 | Switch the radio off. SD down. Switch on. Move SD up at the warning, RTN on the checklist | The switch warning shows and names SD. It goes away when SD is up. After the checklist: CH7 is -100 and no "landing" plays (the arm switch was low when the logic started, B-D16) |
| A4 | Throttle at centre, switch the radio off and on | The throttle warning shows |
| A5 | Channel monitor. Move SD up and down | CH5 is -100 with SD up and +100 with SD down. No other channel moves |
| A6 | Move SC through 3 positions | CH6 is -100, 0, +100 for up, centre, down. No other channel moves |
| A7 | Move SA | CH8 is -100 up and +100 down. No other channel moves |
| A8 | Leave everything alone for 10 s | CH7 is -100. CH5 does not change |
| A9 | SD down. Press SE for a moment and let go | CH7 goes to +100 at once and stays. Voice "landing" within 1 s, with a tone and a vibration. CH5 stays +100 |
| A10 | Wait. Count the repeats | "Landing" plays again each 10 s. CH7 stays +100 |
| A11 | Reset: SD up, throttle low, wait | After 6 s (5.5 to 6.5 s by a stopwatch): CH7 goes to -100 and the "tada" tone plays. Not sooner |
| A12 | SD down. Tap SE as short as you can, 10 times, one tap each try, with a reset between | CH7 latches at +100 on each of the 10 taps |
| A13 | SD down. Tap SE two times fast. Wait 10 s | CH7 +100. CH5 stays +100. No siren |
| A14 | Reset. SD down. Tap SE 6 times in 2 s. Wait 10 s | CH5 stays +100. No siren |
| A15 | Reset. SD down. Press SE and keep it down for 10 s | CH7 +100. CH5 stays +100 the whole time. After 5 s the alarm tone plays each 3 s. No siren |
| A16 | Reset. SD down. Tap SE. Inside 1 s press again and hold for 4 s | CH5 stays +100. No siren. (The press is used up) |
| A17 | With stage 1 still set from A16: press SE and hold | After 0.5 to 0.8 s: CH5 goes to -100, the siren and "motor off" play, with a vibration. CH7 stays +100. Let go: CH5 stays -100. Then SD up, as the pilot's rule says (section 6): CH5 stays -100 |
| A18 | Reset. SD down. Tap SE. Wait 3 s. Tap SE for less than 0.3 s | CH5 stays +100. No siren |
| A19 | Make stage 2 (tap, wait 3 s, hold). Then SD up for 2 s and down again | CH5 stays -100 the whole time |
| A20 | Stage 2 set, SD down. Move SC and SA and the sticks | CH5 stays -100, CH7 stays +100. CH6 and CH8 follow their switches |
| A21 | Stage 2 set. SD up, throttle at centre. Wait 10 s | No reset: CH7 stays +100, no "tada" |
| A22 | Throttle low, SD up, hold SE down. Wait 10 s | No reset while SE is down |
| A23 | Let go of SE, SD up, throttle low | "Tada" after 6 s. CH7 -100. Then SD down: CH5 +100 |
| A24 | SD down, throttle at centre. Tap SE (stage 1). Wait 10 s. Switch the radio off with the power button, and on. Move no switch and no stick. Press RTN on each screen that shows | Three screens show, in this order: the throttle warning, the switch warning, the checklist. RTN leaves each. Record the number of key presses (expected 3) and the time from the power button to the main view. After the start: CH7 is +100 and "landing" plays. CH5 is +100 |
| A25 | Reset. Tap SE, wait 3 s, hold SE (stage 2). Wait 10 s. Throttle at centre. Radio off and on, RTN on each screen | The same three screens. CH5 is -100 with SD down. "Motor off" plays |
| A26 | Reset. SD down, throttle at centre. Tap SE. Wait 10 s. Take one battery cell out for 5 s (a power loss, not a switch-off), put it back, start the radio, RTN on each screen | The same three screens, and RTN leaves each. CH7 is +100 after the start. If the radio starts with no warnings and no checklist, note it ("emergency mode"). Record each other alert that shows (clock battery, sound off) |
| A27 | Reset. SD down. Tap SE and take the cell out inside 2 s. Start the radio, RTN on each screen, move no switch | CH7 is +100 from the first frame after the start, and "landing" plays (the latch was not saved; B-D16 latches stage 1 because SD is down). Record what shows |
| A28 | Radio off. Hold SE down. Switch on with SD up, keep SE down | After the start: CH7 +100, "landing". After 5 s the alarm tone. No reset while SE is down. No siren |
| A29 | Radio off. SD down, SE up. Switch on, skip the switch warning, leave the checklist with RTN | CH5 is +100 at once. CH7 is +100 at once, and "landing" plays within 1 s (B-D16). (This is the state a restart in flight needs) |
| A30 | With stage 1 set, SD down: long press on the main view, "Reset flight". Then the same with SD up | Record. Expected with SD down: CH7 stays +100, stage 1 comes back at once (B-D16), and stage 2 clears. With SD up: the latches clear. It is why the menu must not be used in the air |
| A31 | Measure with a stopwatch, 5 times each: tap to "landing"; start of the hold to the siren | Record the times. Expected: under 1 s; 0.5 to 0.8 s |
| A32 | Reset. SD down. Press SE and keep it down. After 3 s let go for a moment, as short as you can, and hold again for 3 s. Do it 10 times, with a reset between | CH5 stays +100 in each of the 10. No siren. (A release under 0.3 s makes no new press, B-F87.) Record each try that gives a siren, and how long the release was |
| A33 | Reset. SD down. Hammer SE as fast as you can for 6 s, from the first press on. Keep the last press down for 3 s more | CH7 +100. CH5 stays +100. No siren |
| A34 | Reset. SD down. Tap SE. Wait 3 s. Hammer SE as fast as you can for 5 s | CH5 stays +100. No siren. (No tap is down for 0.5 s) |
| A35 | Reset. SD down. Press SE and keep it down for 3 s. Let go for 1 s. Press and hold | The siren comes 0.5 to 0.8 s after the second press. CH5 goes to -100. (A real release makes a new press) |
| A36 | Reset. SD down. Tap SE. Inside 1 s press again and keep it down for 4 s (the press is used up). Let go for a moment, as short as you can, and hold again for 3 s | CH5 stays +100. No siren. Then let go for 1 s and hold: the siren comes |
| A37 | In the radio's settings, find the list of enabled features (SYS, "Radio setup"; the name can differ) and switch "Special functions" off for models. Tap SE | "Landing" still plays, with the tone and the vibration. (The file does not use the radio's setting, B-F88.) Switch the feature on again |
| A38 | Reset, and at the "tada" tone press SE at once and hold it for 2 s. Do it 10 times | Record for each: does CH7 stay at +100 after you let go. Expected: in some tries it does not (a press inside 0.1 s after the reset is not latched, B-F89). CH7 is +100 while the button is down in each try |
| A39 | B-D16, the screens. Radio off. SD down. Switch on. At the switch warning move SD up (the warning goes away). At the checklist move SD down again, then RTN | CH7 is +100 and "landing" plays after the checklist. CH5 is +100. (The logic starts after the screens and reads SD there) |
| A40 | B-D16, a start with the arm switch low. Radio off. SD up. Switch on, RTN on the checklist. Wait 3 s. SD down. Wait 10 s. Do it 5 times | CH7 stays -100 each time. No "landing". CH5 goes to +100 with SD down |
| A41 | B-D16, the reset. Radio off. SD down, throttle low. Switch on, skip the switch warning, RTN on the checklist ("landing" plays). SD up. Wait for the "tada" tone. SD down. Wait 10 s | "Tada" 6 s after SD up (5.5 to 6.5 s by a stopwatch). CH7 goes to -100 at the tone and stays -100 with SD down. No "landing" after the tone |
| A42 | B-D16, a short arm switch move. Start as in A29 ("landing" plays). Throttle at centre. SD up for 1 s, then down | CH7 stays +100 the whole time. CH5 is -100 while SD is up, +100 after. "Landing" goes on each 10 s |
| A43 | B-D16, the button after such a start. Start as in A29. Wait 5 s. Tap SE. Wait 3 s. Let go for 1 s, then press and hold SE | The tap gives no siren and CH5 stays +100. The hold gives the siren and CH5 -100 after 0.5 to 0.8 s |
| A44 | B-F93 and B-F95, a hold right after a start. Start as in A29, and press and hold SE as soon as the main view shows. Keep it down for 5 s. Do it 10 times, with a reset and a radio off and on between | No siren in any try. CH5 stays +100. CH7 stays +100 and "landing" plays. (The first press after a start is the tap) |
| A45 | B-F93, a saved stage 1. Tap SE, wait 10 s (the latch is saved). Radio off and on, RTN on each screen. Press and hold SE for 5 s at once | No siren. CH5 stays +100. Then let go for 1 s and press and hold: the siren comes 0.5 to 0.8 s later, and not sooner than 2 s after the first press. Record the time from the start to the siren (the model: 5 s or more; B-F95) |
| A46 | B-F93, hammering after a start. Start as in A29. Hammer SE as fast as you can for 6 s from the main view on, then keep the last press down for 3 s | No siren. CH5 stays +100 |
| A47 | B-F93, the lockout after a start. Start as in A29. Wait 5 s. Tap SE. Let go for 0.5 s and press and hold for 3 s | No siren: the hold reached its 0.5 s inside 2 s of the tap. Then let go for 1 s and hold again: the siren comes |
| A48 | B-F93, the shortest path. Start as in A29. Tap SE as soon as the main view shows. Then, again and again: let go for 1 s, press and hold for 1 s, until the siren. Do it 10 times, with a radio off and on between | Record the time from the main view to the siren with a stopwatch. Expected: about 5 to 6 s (the model: 5.0 s or more; our reading of EdgeTX: never sooner than 2.5 s after the start). Tell the owner if one is shorter than 2.5 s |

### Part B: the transmitter with the FC (propellers off, no motor power)

| Step | Do | Pass line |
| --- | --- | --- |
| B1 | Read the FC parameters | `RC5_OPTION` 165, `RC7_OPTION` 18, `FLTMODE_CH` 6, `RC6_OPTION` 0, `RC8_OPTION` 0 |
| B2 | Radio Calibration screen. SD up, down | Channel 5 reads 1000 and 2000 us, within 30 us |
| B3 | SC up, centre, down | Channel 6 reads 1000, 1500 and 2000 us. The centre is between 1492 and 1508. The mode shows ALT_HOLD, GUIDED, RTL (GUIDED and RTL need a GPS position) |
| B4 | SA up, down | Channel 8 reads 1000 and 2000 us. The companion records one approve for each move up to down (Cubie README, step 10) |
| B5 | SD up. Tap SE | Channel 7 reads 2000 us and stays. The FC shows LAND within 1 s |
| B6 | Reset on the transmitter | Channel 7 reads 1000 us. The FC shows the mode of the mode switch again |
| B7 | Stage 1 set. Try to arm: SD down, then from Mission Planner | The FC refuses (LAND is not armable). Record the message |
| B8 | SC up. SD down in ALT_HOLD: the FC arms (no motor power). Tap SE, wait 3 s, hold SE | At the tap: LAND. At the hold: channel 5 reads 1000 us with SD still down, and `Disarming motors` shows 5 s later or sooner |
| B9 | Stage 2 set, SD down. Try to arm from Mission Planner | Refused: `Arm: Motors Emergency Stopped` |
| B10 | Reset. Arm in ALT_HOLD. Switch the transmitter off | `Radio Failsafe`. Channel 5 on the screen does **not** go to 1000 us during the loss (B-F46). Record what each channel shows |
| B11 | Switch the transmitter on again, SD down. Move no switch. RTN on each screen (the warnings and the checklist) | `Radio Failsafe Cleared`. Channel 5 reads 2000 us. Channel 7 reads 2000 us (B-D16), and the FC shows LAND. Record whether the FC arms or changes mode. Record the time from the power button to `Radio Failsafe Cleared` |
| B12 | Disarmed, FC in ALT_HOLD, transmitter off. SD down. Transmitter on, RTN on each screen | Channel 5 and channel 7 read 2000 us (B-D16). Record whether the FC arms, and its messages in order (an arm, LAND). In SITL, before B-D16, it armed in ALT_HOLD (section 10, point 5). If it arms: this is the ground hazard of section 3.5; tell the owner |
| B13 | Stage 1 set for more than 10 s, FC in LAND. Take a battery cell out of the transmitter for 5 s, start it again, RTN on each screen | `Radio Failsafe`, then cleared. Channel 7 reads 2000 us after the return. The FC is in LAND the whole time (`FS_OPTIONS` bit 3; the FC file holds 24) |
| B14 | The same, but take the cell out inside 2 s after the tap | Channel 7 reads 2000 us after the return (B-D16). The FC is in LAND the whole time. Record the mode the FC shows after the return |
| B15 | Stage 1 set, FC in LAND. Move SC to a different position | Record: the FC leaves LAND for the new mode, channel 7 still reads 2000 us (section 10, point 4) |
| B16 | In the ExpressLRS tool: read the packet rate, switch mode, telemetry ratio, Model Match. Select a different model on the radio and try to move the FC's channels | Record the settings. With Model Match on, the other model moves nothing on the FC |
| B17 | The restart time (B-F84). FC armed in ALT_HOLD, no motor power. SD down, throttle at centre. Take a battery cell out of the transmitter, put it back at once and start the radio. Press RTN on each screen as fast as you can. 5 times | Record for each: the time from the moment the cell is out to `Radio Failsafe Cleared`, and the time from the power button to it. If each time is above 5 s, a lost stage 2 latch cannot start the motors after a power loss (section 3.5). If one is 5 s or less: tell the owner |
| B18 | Stage 2 from the button, with the FC armed (no motor power). At the siren take a battery cell out of the transmitter, put it back and start the radio, RTN on each screen. Do not move SD | Record: channel 5 after the return (expected 2000 us: the latch was not saved), channel 7 (expected 2000 us: B-D16), the FC's mode, the time from the motor stop message to the return, and whether the FC is armed then. Then do it again with SD up right after the siren: channel 5 and channel 7 must read 1000 us after the return |
| B19 | B-D16, a restart in normal flight. FC armed in ALT_HOLD (no motor power), no stage set, SD down, throttle at centre. Take a battery cell out of the transmitter for 5 s, start it again, RTN on each screen, move no switch | `Radio Failsafe Cleared`. Channel 7 reads 2000 us and the FC shows LAND within 1 s of it. Channel 5 reads 2000 us. "Landing" plays on the radio |
| B20 | B-F93 with the FC. As B19, then press and hold SE as soon as RTN left the last screen, for 5 s | Channel 5 reads 2000 us the whole time. The FC stays in LAND and does not stop the motors |

### Part C: with motor power, propellers off (only if the owner chooses to)

| Step | Do | Pass line |
| --- | --- | --- |
| C1 | Arm in ALT_HOLD, a little throttle so that the motors turn. Tap SE | The FC shows LAND. The motors keep turning. Film the radio and the motors together |
| C2 | Wait 3 s, hold SE | The motors stop. Measure the time from the start of the hold to the stop on the film (expected 0.8 to 1.1 s) |
| C3 | Reset. Arm, motors turning. SD up | The motors stop. Measure the time (expected 0.2 to 0.4 s) |
| C4 | Arm, motors turning, tap SE. Measure from the tap to the FC's LAND message on the film | Record the time (expected 0.25 to 0.5 s) |

## 9. Facts and sources

"Source" means the file was read on 2026-11-29. "Unverified" means not
confirmed from a document or a source file.

### 9.1 RadioMaster Pocket

| Fact | Source |
| --- | --- |
| Switches SA (self locking), SB, SC, SD (self locking) on the top; SE momentary and the S1 dial on the back; SYS, RTN, PAGE, TELE, MDL buttons, trims and the menu wheel on the front; a speaker | RadioMaster "POCKET Quick start guide", page 2, "Remote control overview" (PDF copy at xcopter.com) |
| SA and SD have 2 positions, SB and SC have 3, SE is a toggle (momentary); one pot | EdgeTX 2.12.5 `radio/util/hw_defs/switch_config.py` and `pot_config.py`, entry `pocket` |
| EdgeTX lists SA, SB, SE as "left side" and SD, SC as "right side" | The same file. The guide's drawing of the back is a mirror view. The side of SE on the radio: unverified |
| SA and SD have LEDs that show the position | RadioMaster product page, radiomasterrc.com |
| Internal ExpressLRS module, 2.4 GHz, 25 to 250 mW; the guide recommends 100 mW at 500 Hz | Quick start guide, page 3 |
| 128x64 screen, 2 x 18650 cells, EdgeTX | Quick start guide, page 4 |
| A vibration motor | EdgeTX builds the Pocket with haptic support (`targets/taranis/CMakeLists.txt`). The part itself: unverified |

### 9.2 EdgeTX

| Fact | Source |
| --- | --- |
| The latest stable release is 2.12.5, 2026-10-17. 3.0.0 is a release candidate | github.com/EdgeTX/edgetx/releases; tag list |
| The Pocket is the target `PCBX7` with `RADIO_POCKET`, CPU STM32F407xE. It uses the 128x64 model table | `targets/taranis/CMakeLists.txt`, `storage/yaml/yaml_datastructs.cpp` |
| A model is `MODELS/modelNN.yml` on the SD card. EdgeTX adds every such file it finds at start to its list | `storage/modelslist.cpp` (`loadYaml`), `storage/sdcard_yaml.cpp` |
| Keys: `mixData`, `expoData`, `logicalSw`, `customFn`, `curves`, `switchWarning`, `disableThrottleWarning`, `displayChecklist`, `moduleData` (`failsafeMode`, `mod.crsf`) | `yaml_datastructs_128x64.cpp`; listed in `pocket/edgetx_keys.json` |
| The reader has no comment handling. A file with no `checksum` line is read | `storage/yaml/yaml_parser.cpp`, `storage/sdcard_yaml.cpp` |
| Logical switch functions: AND, OR, Edge (two times; `<` acts at the first time with no release), Timer, Sticky (V1 sets, V2 clears, "Persist" option), "AND switch", "Delay", "Duration" | EdgeTX manual, "Logical Switches" (manual.edgetx.org, B&W radios); `switches.cpp` |
| The logical switches are worked out once each 10 ms, in number order, not in each mixer cycle. A switch that reads a higher number, or itself, reads the value of the pass before | `mixer.cpp` (`evalFlightModeMixes`: `if (tick10ms) evalLogicalSwitches`), `switches.cpp` (`evalLogicalSwitches`, `getSwitch`) |
| Sticky and Edge switches and every delay and duration move on a 0.1 s tick. The tick comes after the pass of the logical switches, in the same mixer cycle | `mixer.cpp` (`doMixerPeriodicUpdates`), `tasks/mixer_task.cpp`, `switches.cpp` (`logicalSwitchesTimerTick`) |
| A sticky switch has one "last value" bit for both inputs. It watches V1 while it is off and V2 while it is on | `switches.cpp` (`logicalSwitchesTimerTick`, the sticky branch) |
| An Edge switch counts its time on the tick. Only a tick that sees the input off sets the count back | `switches.cpp` (`logicalSwitchesTimerTick`, the Edge branch) |
| A delay starts again at each pass in which the condition is false. A duration that runs goes on when the condition goes false | `switches.cpp` (`getLogicalSwitch`, "DurationAndDelayProcessing") |
| A logical switch can read its own state. The radio's editor offers every logical switch as an input | `switches.cpp` (`getSwitch`), `gui/gui_common.cpp` (`isSwitchAvailable`) |
| The model's special functions run only when the model says ON for them, or GLOBAL with the radio setting on. The same rule holds for the radio's global functions | `mixer.cpp` (`evalMixes`), `edgetx.cpp` (`FEATURE_ENABLED`, `modelSFEnabled`, `radioGFEnabled`) |
| `noGlobalFunctions` 1 is turned into `radioGFDisabled` OFF at a model load. The source marks that code for removal | `storage/storage_common.cpp` (`postModelLoad`) |
| The reader parses `def` of a logical switch and of a special function with the `func` it has read so far. Other keys can be in any order | `storage/yaml/yaml_datastructs_funcs.cpp` (`r_logicSw`, `r_customFn`), `yaml_tree_walker.cpp` (`findNode`) |
| A mix line with "Replace" replaces what the lines above made. Lines run top to bottom. A line whose switch is off is skipped | EdgeTX manual, "Mixes"; `mixer.cpp` |
| At power-on and at a model load every logical switch starts false. Then sticky switches with "persist" are set from the saved state. So a model load does not clear a saved latch | `edgetx.cpp` (`flightReset`), `storage/storage_common.cpp` (`postModelLoad`), `switches.cpp` (`logicalSwitchesInit`) |
| Each change of a sticky switch marks the model for saving, with or without "persist". So does a trim button. The model file is written 5 s after the last mark on the Pocket, and at a normal switch-off | `switches.cpp` (`evalLogicalSwitches`), `storage/storage_common.cpp` (`storageDirty`), `storage/storage.h` (`WRITE_DELAY_10MS` 500 for `PCBTARANIS`, `TIME_TO_WRITE`; the Pocket has no `RTC_BACKUP_RAM`), `edgetx.cpp` (`setTrimValue`, `edgeTxClose`) |
| At a normal start the radio checks throttle, switches and the checklist first. It starts to send after them. A key skips the throttle and the switch warning | `edgetx.cpp` (`edgeTxInit`: `checkAll` before `pulsesStart`; `checkThrottleStick`), `switches.cpp` (`checkSwitches`) |
| The EXIT key leaves the checklist only when it is not interactive. With "interactive" only ENTER after the last line leaves it | `gui/common/stdlcd/view_text.cpp` (`menuTextView`) |
| The checklist screen shows 7 lines of 21 columns | `gui/common/stdlcd/lcd_common.h` (`LCD_COLS`, `NUM_BODY_LINES`) |
| After a restart by the watchdog ("emergency mode") the radio skips the splash and the checks and sends at once | `edgetx.cpp`, `hal/abnormal_reboot.h` |
| A start sets every logical switch to false. Only sticky switches with "persist" get their saved state back. A plain switch that reads its own state holds itself from then on, until the next start (B-D16) | `edgetx.cpp` (`flightReset`), `switches.cpp` (`logicalSwitchesReset`, `logicalSwitchesInit`, `getSwitch`) |
| The mixer, and so the first pass of the logical switches, starts after the throttle warning, the switch warning and the checklist | `tasks.cpp` (`menusTask`: `edgeTxInit`, then `mixerTaskInit`), `edgetx.cpp` (`edgeTxInit`: `checkAll`, then `pulsesStart`), `pulses/pulses.cpp` (`pulsesStart`) |
| At a watchdog restart the Pocket reads the model from the card, as at a normal start. It has no backup RAM (STM32F407xE, so no `RTC_BACKUP_RAM`). `edgeTxInit` then calls `storageReadRadioSettings`, which mounts the card (`sdInit`), and `storageReadAll`, which calls `loadModel` and so `postModelLoad`. Only the second `sdInit`, the logs and the checks are skipped. If the card cannot be read, the radio has no model logic at all; that case was not read further | `edgetx.cpp` (`edgeTxInit`), `storage/sdcard_yaml.cpp` (`storageReadRadioSettings`), `storage/sdcard_common.cpp` (`storageReadAll`, `loadModel`), `targets/taranis/CMakeLists.txt` |
| At a start the 0.1 s tick can run in each 10 ms cycle: at most 28 ticks in the first 0.28 s. The first cycle adds the 10 ms clock since boot, cut to 8 bits, to the tick counter. In 1 boot of 256 that value is 0, and the first cycle works out no logical switch (B-F95) | `mixer.cpp` (`doMixerPeriodicUpdates`: static `lastTMR` 0, `uint8_t tick10ms`, `s_cnt_100ms`; `evalFlightModeMixes`: `if (tick10ms)`), `edgetx_types.h` (`tmr10ms_t` is `uint32_t`) |
| A momentary switch cannot be in the switch warning | `myeeprom.h` (`SWITCH_WARNING_ALLOWED`) |
| The checklist is `MODELS/<model name>.txt`. With "interactive", lines that begin with `=` are boxes | EdgeTX manual, "Model Setup"; `gui/common/stdlcd/view_text.cpp` |
| Special function repeat: one time, one time but not at start, or each N seconds | EdgeTX manual, "Special Functions"; `yaml_datastructs_funcs.cpp` |
| "Arm using CH5" or "Switch" for a CRSF module | `pulses/crossfire.cpp`, `dataconstants.h`; ExpressLRS "Radio Preparation" |
| The voice files `landin.wav`, `motoff.wav` are in the English pack | github.com/EdgeTX/edgetx-sdcard-sounds, `voices/en-US.csv` |
| Whether a version before 2.12 has the sticky "persist" option | Unverified. Only 2.12.5 was read |

### 9.3 ExpressLRS

| Fact | Source |
| --- | --- |
| Channel 5 (AUX1) is the arm channel: 1 bit, sent in every packet, about 1000 us disarmed and about 2000 us armed | expresslrs.org, "Switch Modes" |
| The bit is 1 above 1500 us. The receiver puts out 1000 or 2000 us | ExpressLRS source (master `d633a05`, 2026-11-26; release 4.1.0), `src/include/crsf_protocol.h` |
| Hybrid: channels 6 to 11 have 2, 3 or 6 positions (3 bits), channel 12 has 16. One of these channels goes in each packet, in turn (7 slots) | "Switch Modes" |
| Wide: channels 6 to 12 have 64 positions (128 on some version 3 settings), in turn (8 slots) | "Switch Modes" |
| A centred 3-position switch arrives as 1500 us in Hybrid and as 1507 us in Wide | Worked out from `crsf_protocol.h` (`CRSF_to_N`, `N_to_CRSF`). Not seen on a receiver |
| Update time of channel 5: one packet (2 ms at 500 Hz, 4 ms at 250 Hz, 6.7 ms at 150 Hz, 20 ms at 50 Hz). Channels 6 to 8: 7 packets in Hybrid (14, 28, 47, 140 ms) and 8 in Wide (16, 32, 53, 160 ms) | Worked out from "Switch Modes" (rate divided by slots). Not Measured |
| With the arm channel high: dynamic power is fully on, race telemetry mode stops telemetry, and the buttons and joystick of an external module, "Bump to Share" and VTX admin are off. The switch mode can change only when disarmed and with no receiver connected. The page names no other change of telemetry or power with channel 5 low | "Switch Modes" |
| Version 4: "Arm using CH5" is the default. With "Arm using Switch" channel 5 comes from a switch, not from the mixer | expresslrs.org, "Radio Preparation" |
| On a link loss the receiver sends no channel frames on CRSF. It sends a frame only when a packet came | ExpressLRS source, `src/src/rx-serial/SerialCRSF.cpp`, `devSerialIO.cpp`. The ExpressLRS documents do not say it |
| Model Match: with a mismatch the link connects but the receiver sends nothing to the FC | expresslrs.org, "Model Config Matching" |
| ADC filter off for a flight controller | "Radio Preparation" |

What ArduPilot needs: `FS_THR_ENABLE` 1 and "no signal" from the receiver.
The FC then sees the loss after `RC_FS_TIMEOUT` (1.0 s) with no frames, and
does not see channel 5 go low (ardupilot.org, "Radio Failsafe"; B-F46). The
FC file has both lines.

### 9.4 ArduCopter 4.7.0 (source, tag `Copter-4.7.0`)

| Fact | Source |
| --- | --- |
| An option channel is low below 1200 us and high above 1800 us | `RC_Channel.h` |
| A switch must be stable for 0.2 s before the FC acts. Option channels are read 10 times each second, in channel order; the mode channel in the 250 Hz loop | `RC_Channel.cpp` (`SWITCH_DEBOUNCE_TIME_MS`), `Copter.cpp` |
| Option 18 high sets LAND. When the channel leaves high, the FC goes to the mode of the mode switch, but only if the mode is still LAND | `RC_Channel_Copter.cpp` (`do_aux_function_change_mode`); ardupilot.org, "Auxiliary Functions" |
| The mode channel acts when its position changes | `RC_Channel.cpp` (`read_mode_switch`) |
| LAND is not armable | `mode.h` (`ModeLand::allows_arming`) |
| At the first radio read after the FC starts, the arm switch position is taken with no action | `RC_Channel.cpp` (`init_position_on_first_radio_read`); B-F56 |
| After a radio failsafe clears, the FC keeps the failsafe mode. The pilot must move the mode switch to get the mode back | ardupilot.org, "Radio Failsafe" |

## 10. What this design needs from the FC side

The points below were open when this README was written. The FC-side work
of B-D12 has run them since, on the pinned SITL (ArduCopter 4.7.0). It
played channel series of the fixture `f_radio_estop_sequences.json` on
SITL's RC input port, not by RC override (B-F59), 2 runs each. Each point
says what the FC did and where the result is.

- "FC README" is `v2/deploy/fc/README.md`. "Row" is a row of the failure
  matrix in its section 12.5.
- "Not shown" means that the FC README has no result.
- All results are SITL findings. Nothing is Measured.
- A transmitter that sends nothing was played as a radio failsafe (the
  throttle channel at 900 us). That SITL setup has no "no frames" input (FC
  README, section 12.6).
- Note 2026-11-29, after the review (finding B-F87): the press rule
  changed after these runs. The channel output of each of the 26 series
  is the same as before. Only the line `contract_sha256` of the fixture
  changed. So each result below still belongs to its series.
- The FC README named 15 of the 26 series at first, and contract finding
  B-F74 named one more. Not named then: `flight_no_press`, `stage_1_press`,
  `tap_then_early_hold`, `first_press_held`, `second_press_across_lockout`,
  `second_press_too_short`, `reset_blocked_by_throttle`,
  `reset_blocked_by_button`, `power_on_arm_low`, `power_on_button_stuck`.
- Note 2026-11-29, later (contract finding B-F84): the FC side has played
  these ten too, 2 runs each. Its README has them in the table "The other
  series of the fixture" of section 12.5. So all 26 series are played.
  `tx_restart_stage_2_kept` is row 63 there.
- A slow SITL test of the FC side reads two series from the fixture by
  name: `stage_1_then_stage_2` and `tx_off_and_on_stage_1`. A fast test
  here holds the two names and the shape that the FC test needs.
- Note 2026-11-29, decision B-D16: the start rule changed the channel
  output of three series, and four series are new (section 3.5.1). The
  results below for the three are for their output before B-D16. The FC
  side has not played the new output yet. Changed: `tx_restart_idle`
  (channel 7 high after the restart), `tx_restart_stage_1_lost` (channel 7
  high after the restart, and its press after the restart now gives
  channel 5 low at 12.61 s), `power_on_arm_high` (channel 7 high from the
  first frame). New: `power_on_arm_high_then_reset`,
  `tx_restart_stage_2_lost`, `tx_restart_stage_2_lost_arm_low`,
  `tx_watchdog_restart_stage_1`. The two series of the slow FC test did not
  change.

1. **Stage 1 and stage 2 from each mode.** The four series of this point
   hold channel 6 at 1500 us, the GUIDED position. `stage_1_then_stage_2`
   and `stage_1_then_arm_switch`: LAND 0.28 to 0.30 s after channel 7 went
   high, and the motor stop 0.28 to 0.30 s after channel 5 went low (row
   38). `arm_switch_stop`: the motor stop from a GUIDED hover with no stage
   1 (row 31). `stage_1_press`: not shown by name. Its channel series is
   the same as that of `double_tap`, which is in row 38. The other modes
   were flown with hand-made channel values, not with the series. Stage 1
   gave LAND from GUIDED, RTL, ALT_HOLD, a takeoff climb, the ground and
   with no position (rows 1 to 10). Stage 2 stopped the motors in LAND,
   GUIDED and RTL and with no position (rows 30 to 33 and 35), and in
   ALT_HOLD (B-F56). In a radio failsafe neither stage acted (row 34). Not
   shown: LOITER (row 6), and stage 2 in a takeoff climb (row 7).
2. **A short press.** `stage_1_short_tap`: the FC reached LAND, 0.28 to
   0.30 s after channel 7 went high (row 38). The latch is what makes a tap
   work. A channel 7 pulse of 100 ms and one of 160 ms did nothing, and a
   pulse of 300 ms gave LAND for 0.5 s only (row 39).
3. **A transmitter restart.** In the series the frames stop for 4 s and
   return.
   - `tx_restart_idle`: the FC flew RTL in the loss and stayed in RTL after
     it. Channel 5 high in the first frame back stopped nothing and armed
     nothing (row 25).
   - `tx_restart_stage_1_kept` and `tx_off_and_on_stage_1`: the landing
     continued in the loss and after it. The vehicle landed and the FC
     disarmed (row 24). The FC file holds `FS_OPTIONS` 24 for this (row
     13).
   - `tx_restart_stage_1_lost`: the landing continued in the loss. 0.48 s
     after the link was back with channel 7 low the FC was in GUIDED, the
     mode of the mode switch, and the vehicle hovered. The new press gave
     LAND again after 0.28 s. Channel 5 high in the first frame back
     stopped nothing (row 23).
   - The mission after channel 7 goes low again: shown with a hand-made
     flight, not with the series (FC README, section 12.6; B-F71). The
     mission stayed in its `LAND` state. The vehicle stayed in GUIDED,
     armed and in the air, for the 88 s to the end of the run. Only the
     pilot or an FC failsafe brings it down then.
   - `tx_restart_stage_2_kept`: the FC had stopped the motors and disarmed
     before the loss, and nothing changed after it (row 63; B-F74).
   - A stage 2 latch that is lost (section 3.5): shown with a scratch
     series, not with a fixture series (rows 64 to 66; B-F84). With the
     link back 2 s or 4 s after the motor stop and channel 5 high, the
     motors started again. With the link back after 7 s they did not. The
     pilot's rule of section 6 closes it: arm switch to disarmed after
     stage 2 from the button.
   - The 4 s is still a guess. The real restart time is a bench value
     (section 8, steps A24, B11 and B17).
4. **The mode switch moves in stage 1.** `mode_switch_moved_in_stage_1`:
   the FC went to the mode of the new position 0.18 s after the move:
   ALT_HOLD, then RTL. Channel 7 stayed high, and LAND did not come back
   (row 26). The source reading said the same (B-F78). The next press of
   the pilot is press 2. The decision is open: section 11, point 5, and FC
   README, section 12.9, point 4. Until then the pilot rule of section 6
   holds. The FC README has the same rule (its section 12.3).
5. **Power-on with the arm switch high.** `power_on_arm_high`, on a
   disarmed FC that saw channel 5 low before: the FC armed in ALT_HOLD
   0.3 s after the link was back. The motors turned at idle 2 s later (row
   43). No FC parameter closes this (FC README, section 12.9, point 6). In
   GUIDED, RTL and LAND a channel 5 that goes high does not arm (FC README,
   section 12.1).
6. **After the landing.** Channel 7 stays high until the reset. LAND is not
   armable: the FC refused the arm switch and a MAVLink arm (row 41).
   `ground_button_test`: LAND 0.2 to 0.3 s after channel 7 went high,
   ALT_HOLD 0.5 s after it went low, disarmed all the time (row 45).
   `reset_on_the_ground`: at the reset the FC went to the mode of the mode
   switch and stayed disarmed. That mode was GUIDED, because the series
   holds channel 6 at 1500 us. Channel 5 high after it did not arm (row
   44). New from the FC side: the mode switch must be at ALT_HOLD before
   the reset. With the mode switch still at GUIDED and the arm switch high,
   the FC went to GUIDED when channel 7 went low, and a MAVLink arm then
   passed (row 42). Sections 3.7 and 6 have the rule now.
7. **Saved latches at power-on.** `power_on_latches_saved`: LAND 0.2 to
   0.3 s after the FC read channel 7 high. ALT_HOLD 0.5 s after channel 7
   went low at the reset. The FC was disarmed all the time (row 45). The FC
   does not hold LAND against the mode switch (rows 40 and 41; section
   3.8).
8. **Stage 2 inside LAND, and the reset 6 s later.** Stage 2 in a stage 1
   landing: the motor outputs stopped after 0.28 to 0.32 s, and the FC
   disarmed 5.0 s after the stop (row 30). `reset_on_the_ground`: the FC
   disarmed 5.0 s after the stop, before the reset came (row 44). The FC
   README asks for the same order: no reset sooner than 5 s after a motor
   stop (its section 12.2). The tie to `DISARM_DELAY` is a fast test here;
   a change of `DISARM_DELAY` must change `reset_hold_s`.
9. **The values.** The series hold 1000, 1500 and 2000 us, and the FC acted
   on them. Not shown: 1507 us (the centre in Wide mode), 988 us and
   2012 us. The FC README gives the limits: low is below 1200 us, high is
   above 1800 us, and the centre must be inside 1491 to 1620 us (its
   section 12.2). The real values are a bench check (section 8, steps B2 to
   B5).

## 11. Open points for the owner

The FC README has a second list (`v2/deploy/fc/README.md`, section 12.9).
Where a point here and a point there are about the same question, each one
names the other.

1. **The controls.** Decided for now (B-D18, Samuel, 2026-11-29: "pocket
   controls sure yeah we can decide in a sec"): SE stop button, SD arm, SC
   mode, SA approve, SB not used. He may change them when he has the radio
   in his hands. Each assignment stays Provisional. Check on which side SE
   is. The yes to the channels and values of the FC side is open (FC
   README, section 12.9, point 1).
2. **The press timing.** Decided for now (B-D18: "the times are fine rn"):
   lockout 2.0 s, release 0.3 s, hold 0.5 s, reset 6.0 s. Each time stays
   Provisional. A shorter lockout makes the button's stage 2 faster and a
   panic fall more likely. The FC needs no wait between the two stages (FC
   README, section 12.5, row 36). So the lockout is for the pilot only. A
   longer release time makes an unwanted press 2 less likely and asks more
   patience of a pilot who wants it. Note: after a start the lockout can be
   shorter on the radio (section 3.5.1, B-F95).
3. **The EdgeTX version on the Pocket.** The file is for 2.12.5.
4. **ExpressLRS settings.** Version, packet rate, switch mode, "Arm using",
   Model Match. Proposal: 250 Hz, Hybrid or Wide, "Arm using CH5", Model
   Match on. The FC needs a receiver that sends nothing on a link loss (FC
   README, section 12.2, and step 12 of its section 12.7).
5. **The mode switch in stage 1.** Proposal: it stays free, with the pilot
   rule of section 6. SITL showed the case (section 10, point 4). The same
   question is in FC README, section 12.9, point 4. That point lists what
   the FC could do, with the LAND slot on the mode channel (section 3.6
   here).
6. **A restart with the arm switch high.** Decided for now (B-D16): it
   comes back in stage 1 (section 3.5.1). The bench decides if it stays
   (steps A39 to A48, B19, B20). After a start the button starts again: a
   hold right after a restart gives no stage 2 (B-F93). Open: what the FC
   does with the new series (`power_on_arm_high` may still arm the FC on
   the ground, row 43).
7. **A second stage 1 from the button ("land again").** Deferred by B-D17:
   not built (the main session's reading of Samuel's answer). The FC side
   raised it (FC README, section 12.9, point 5). After a landing that did
   not hold, the FC takes LAND again only when channel 7 goes low for 0.2 s
   and then high. The press logic as built never puts channel 7 low in
   stage 1, and a short press in stage 1 does nothing. If Samuel wants it,
   it comes as its own decision row.

8. **A contact break inside press 2** (finding B-F87). As built, and so it
   stays for now (B-D18): the 0.5 s start again and the press stays valid.
   The stricter rule "a break uses the press up" is not built; the bench
   test of the real button comes first (steps A32 to A36). With that rule
   the pilot must let go for 0.3 s and hold again. That is stricter against
   a fall and worse with a button that bounces.
9. **The checklist at model start** (finding B-F88). As built: plain text
   that RTN leaves, one key press more in a restart in flight. The other
   choice: no checklist at start (`displayChecklist` 0), and the text in
   this README only.

## 12. Checks

From `v2/`, through the wrapper:

    /home/user/swrun fast uv run pytest tests/drone/test_f_radio_estop.py -q
    /home/user/swrun fast uv run python deploy/radio/estop_reference.py check

The second command fails when the fixture is not what the model writes for
the present contract. `estop_reference.py write` writes it again. The model
has no random input, so it takes no seed.

The check of the Pocket file against the reference model is not one of
these commands. It ran by hand on 2026-11-29, with scratch scripts that are
not in the repo, in an emulation of the EdgeTX logical switch code (section
5.6 says what that check cannot show). The counts below are for the file
with B-D16 and the restart of the button (30 named series, L1 to L20). The counts of the run before B-D16 are in
contract finding B-F89.

| Check | Runs | Result |
| --- | --- | --- |
| The 30 named series, events moved over the 10 phases of the tick | 300 | The same values at the same times in 299. `reset_on_the_ground` at one phase: the reset comes 0.1 s later in the emulation |
| The 30 named series, each start at each of the 10 phases of the radio's tick | 300 | The same values in the same order in each |
| The 30 named series, each start with a burst of fast ticks (62 boot times) or with no first pass (1 boot time; B-F95) | 1890 | The same values in 1880, with times within 0.1 s. The 10 others are the boot with no first pass: the first frame of a start has channel 7 low for 10 ms |
| Random series, the radio's tick in step with the model: the button alone; with the arm switch and the throttle; also with power losses and switch-offs | 12 000 | 9 differences, all of one known kind: a power-on on the ground with saved latches and the arm switch low, where the reset comes 0.1 s later on the radio (section 5.2) and a press falls in that 0.1 s. The same 5 come for one seed with the files of `main`, so they are not from B-D16 |
| Random series, a random tick phase at each start, the model at the same phase | 12 000 | No difference. 24 resets come 0.1 s later in the emulation |
| Random series, a random boot time at each start (a burst of fast ticks), values only | 12 000 | The values differ in 758 (6 %). This is the burst of B-F95: the timers run fast after a start. The differences were not sorted further |
| One press, or hammering, right after each of four kinds of start, over all 256 boot values | 17 408 | No stage 2 (the model: none in 68) |
| The shortest start to stage 2 from the button, over all 256 boot values (section 3.5.1) | 12 x 256 | 2.56 s after the start, and 2.0 s or more after the first press. The model: 5.01 s |
| Hand mutations of the B-D16 switches and of L18 to L20, the named series and 24 restart cases over the 10 phases | 13 x 540 | As built, L15 and L16 exchanged, and `SD2` in place of `!SD0`: no difference. Each other one differed: stage 1 set by L1 only 129; no `Start` line 139; L15 that does not hold itself 250; L16 without L15 250; the window from L2 30; the release from L2 30; L20 without L18 60; L20 without the settle switch 30; a settle delay of 20 ticks 30; L18 that does not hold itself 130 |

A random series has 1 to 14 events. Presses last 10 ms to 3 s, and the
times between events are 10 ms to 7 s, with many values near the 0.3 s,
0.5 s, 2.0 s and 5.0 s of the rule. It starts in flight, on the ground, or
on the ground with the arm switch high, at a start or after a normal one.
The arm switch can move while the radio is off. Two seeds (20261129 and 7),
2000 series each for each row and kind. "No difference" means: the same
values of channel 5, channel 7 and the two latches, in the same order, each
change at the same 10 ms step, but for a reset that may come 0.1 s later
(section 5.2). 7144 of the 12 000 series of the matched row reach stage 2,
and 2753 have a start with the arm switch high. The 39 cases of section
3.3 were not run again: each starts in flight after a normal start, where
the rule of B-D16 does not act.
