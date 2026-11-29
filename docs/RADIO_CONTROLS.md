# GX12 controls: master arm, stand/lay switch, macro buttons

Design and operator reference for the control scheme Austin asked for on
2026-11-28: *SA arms and disarms every motor; SD stands the robot up or lays
it down (and it recovers by itself if it falls); the six buttons run tricks;
the sticks keep working as before; the screen shows the robot.*

Code: `src/posture.h` (state machine), `src/macros.h` (buttons and sequences),
`src/main.cpp` (wiring), `radio/SCRIPTS/TELEMETRY/hop.lua` (screen),
`scripts/radio_model_controls.py` (radio model). Tests: `tests/test_posture.cpp`,
`tests/test_macros.cpp`, `tests/radio/test_hop.lua`, `tests/test_link_host.py`
(`PostureControlTests`), `tests/test_radio_model_controls.py`.

**Status:** built and tested offline only (native tests, emulator, Lua host
tests). The radio model and screen are installed on the GX12. The robot still
runs the earlier firmware until the posture image is installed; the radio
changes are compatible with it (same SA/SD channels, CH3 unused there).
Nothing here has moved the robot yet. See the hardware ladder at the end.

## Channel map

| CH | GX12 | Robot (posture firmware) |
|---:|---|---|
| 1 | Right stick X | Steering (ground drive; standing drive while balancing) |
| 2 | Right stick Y | Throttle (ground drive; standing drive while balancing) |
| 3 | **Buttons SW1–SW6** (was left stick Y, unused) | **Macro buttons** (below) |
| 4 | Left stick X (Rud) | Arm nudge, unchanged |
| 5 | SE | Arm speed, unchanged |
| 6 | SB | Unused by posture (the stand-up is always the hop, the laydown always quick) |
| 7 | SC | Unused (SD replaces balance select) |
| 8 | SF | Unused |
| 9 | **SA** | **Master arm**: on = arm drive and arms, off = every motor off |
| 10 | **SD** | **Stand / lay**: on = stand, off = lie flat |
| 11 | SG | Arm calibration (hold 3 s with SA off); arm Jump position when flat |
| 12 | SH | Event marker while balancing; arm position cycle when flat |
| 13–16 | P1, P2, SL1, SL2 | Unused |

The robot's persisted channel map keeps its slot names: `arm_disarm_arms`
(CH9) is read as the master switch and `arm_disarm_drive` (CH10) as the stand
switch; no settings were rewritten. "On" is the active position (+100 %, toward
the operator); "off" is the position the radio's new startup warnings ask for.
The screen and the robot label say SA ARM / SA SAFE and SD STAND / SD LAY.

## Safety model (unchanged where it matters)

- **SA off disarms everything at once**: a balancing robot gets a hard abort
  (never the soft "balance select off" path), then all six motors stop. It
  drops: as before with the arm switches. SA is also the stop for any posture
  sequence or macro.
- **Arming needs SA and SD seen off first** (the rearm lock, also after boot,
  OTA, a link take-over or an RC-source change): the screen says SA+SD OFF.
  Turning SA on with SD already on never stands up: the screen says CYCLE SD.
- **RC loss** keeps the existing failsafe: drive emergency stop and arm hold
  when not standing; a standing robot stops, holds and after 1 s of loss lays
  itself down (quick laydown, `BALANCE_SIGNAL_LOSS_*`), and a hop in progress
  lowers on its arms. Posture drops every sequence and follows the balance
  state; if the link returns while it is still balancing, SD works as before,
  otherwise SD must be cycled before the next stand-up.
- **Radio override of the Bluetooth link** still triggers on any change of
  CH9 or CH10, now SA or SD. Flick either on the GX12 to stop an agent.
- **Battery**: nothing new starts (stand-up, self-right, macro) while a fresh
  bus voltage reads below 22.0 V; a laydown is always allowed.
- Posture only *requests*; the balance controller still owns tip-up, balance,
  lowering and their aborts. Arm sequences run only while balance is idle.

## Posture state machine (`src/posture.h`)

SD is an intent. Posture compares it with the measured pose (balance-filter
tilt: 0 flat, about 85 standing, ±180 on its back) and acts:

| Pose (balance idle) | SD off (lay) | SD on (stand) |
|---|---|---|
| Flat (abs tilt <= 20°) | READY: ground drive, arm nudge, flat macros | Hop: fast stand-up, floor home first, then balance |
| On its back (140–220°) | ON BACK: manual, or FLIP to self-right | Self-right (arm lever), then hop |
| Propped on its arms (20–70°) after a fall/fault | Lower on the arms to flat | Lower on the arms, then hop |
| Raised by the operator's arm nudge | Manual (left alone) | Lower on the arms, then hop |
| Upright without balance (70–120°) or an odd pose, after a fall | GAVE UP: needs help | GAVE UP: needs help |
| Balancing | Quick laydown (v15), retried every 0.6 s until accepted | Balance; standing drive; standing macros |

States (stable IDs, also in telemetry): 0 OFF, 1 ARMING, 2 READY, 3 STANDING
UP, 4 BALANCING, 5 LAYING DOWN, 6 SETTLING, 7 SELF-RIGHTING, 8 LOWER ON ARMS,
9 FLIPPING, 10 MACRO, 11 ON ITS BACK, 12 BLOCKED, 13 GAVE UP.

- **Falls and retries.** When balance ends with SD still on, posture waits
  for a cool-down (1.5 s) and 1 s of stillness, classifies the pose and
  recovers as above. At most **3 consecutive failed stand-ups** and **2
  self-rights**; then GAVE UP and nothing moves until SD is cycled. Five
  seconds of balancing (or SD off) resets the counters. A refused start (the
  balance controller never left idle) counts as an attempt.
- **Blocked** (waits, clears itself): battery low, motor fault/offline, IMU
  stale, sticks not centered (the hop needs CH1/CH2 neutral), RC lost, SD to
  cycle. The operator keeps manual ground drive and arm nudge while blocked
  or given up.
- **Self-right** is the 2026-11-28 arm lever from `scripts/link_self_right.py`
  moved into firmware (`ArmLever`): wheels released (drive group disarmed),
  mirrored paddles press the floor (left +, right -) at 0.25 rad/s, 0.08 rad/s
  past 75° of progress, pausing while the body turns faster than 90 °/s; stop
  on a 3.5 Nm stall for 0.5 s, moving away from the goal, 2.8 rad, or 60 s.
  Landed = 135° of progress for 0.3 s; hold 2 s; arms back at 0.4 rad/s until
  they meet the floor or the body moves. A fault freezes the arms where they
  are (never lets go of a propped body) and gives up. The drive re-arms after
  landing.
- **Lower on the arms** moves both arms to the Forward reference at 0.5 rad/s
  (the tip-up fault return), pausing above 40 °/s; it needs a Forward
  reference known to be the floor pose (armed lying flat, or set by a floor
  home), otherwise GAVE UP / needs help. Stops on a stall, the body rising
  15°, or 20 s.
- After a hard crash the IMU frame can shift about 2°; the hop's landing trim
  rule (stored trim unless the lying-flat estimate differs by > 1.5°) is what
  guards automatic retries. Reboot after a bad crash, as before.

## Macro buttons (`src/macros.h`)

CH3 carries the six buttons (EdgeTX mixer, `scripts/radio_model_controls.py`):
one line per button, source SWk, weight 2^k %, offset 2^k % (SW1's offset also
carries the -90 % idle level, -88 %). Released: -90 %. Button k adds
4·2^(k-1) %: -86, -82, -74, -58, -26, +38 %. CH3 is a stick channel, sent at
full resolution in every ELRS switch mode. The robot accepts a press only when
the channel jumps straight from a stable idle level (0.5 s) to exactly one
button level (±1.2 %) and holds it two ticks; it fires once per press. Two
buttons at once, a sweeping stick (an old radio model) or a lost frame never
trigger anything. The screen says BUTTONS? UPDATE MODEL when the idle level is
missing.

| Btn | Macro | When | What (all bounded, none tried on hardware yet) |
|---:|---|---|---|
| 1 | JUMP | READY (flat, SD off) | Paddles home, fast mirrored kick into the floor (-0.9 rad at 20 rad/s), retract; abort above 65° tilt |
| 2 | FLIP | READY / ON ITS BACK | Flat: lever over onto its back (rear wheels hold the pivot), then self-right back onto its wheels. On its back: self-right only |
| 3 | TWIRL | READY / BALANCING | Spin in place about one turn (yaw from gyro·gravity): ground steering 0.5, or standing turn 0.30 through the standing pilot |
| 4 | WAVE | READY | Raise and wave the left paddle, then the right |
| 5 | WIGGLE | READY / BALANCING | Flat: steering shimmy with alternating paddles. Standing: gentle forward/back sway (0.12) |
| 6 | PUSH-UPS | READY | Three slow nose lifts on the paddles (-0.8 rad) |

Common rules: armed, healthy, battery ≥ 22 V, still for 0.5 s (flat macros)
or balanced for 1 s (standing macros). Any stick or arm nudge beyond 0.3, a
tilt outside the macro's envelope, a 4.5 Nm arm stall or the 25 s limit
cancels a macro and brings the paddles home slowly (2 rad/s); SD moving
hands control back to posture (a flat macro stops and the robot stands; a
standing macro stops and the robot lies down). SA off stops everything. FLIP's
lever ignores sticks once started (stopping half-way would leave it propped);
SA is its stop. Results (telemetry): DONE, REFUSED, STICKS, TILT, UNSAFE,
STALL, TIMEOUT, FELL, SD.

## Telemetry

- **Radio** (`radio_status.h`, `docs/RADIO_TELEMETRY.md`): the status frame
  grows from 48 to 60 bytes (capability bit 8): arm angles in decidegrees from
  Forward (+ = paddle up, mirrored), posture state, active macro, flags (SD,
  SA, cycle-SD, drive released, macro channel present, Forward known, arms
  owned), attempts used/limit, body rate, last macro + result, posture reason.
  The flight-mode label shows the posture label. Older Lua ignores the block.
- **Link** (`docs/LINK_PROTOCOL.md`): `Status.posture` (state | macro << 5)
  appended (242 bytes), HelloRsp capability `POSTURE` (128).
- **Screen** (`hop.lua` v4.0): page 1 draws the robot from the side (body
  rotated by the tilt, both arms at their angles: left solid with a bar paddle,
  right dotted with a square paddle, resting on the floor line), battery,
  tilt, IMU, armed groups, SD, and the macro / retry count; the title shows
  faults first, then the posture label. Page 4 lists the buttons, highlighting
  the ones usable now, and the last macro result.

## Agents over Bluetooth

`VirtualTransmitter` reads the capability: `arm()` raises `master_arm` (both
groups), `stand_up(retry=False)` / `lower()` move `stand`, `macro("twirl")`
presses a button. Legacy robots keep CH7/CH11. The emulator runs the real
posture controller (`--legacy-controls` for old firmware).
`scripts/link_self_right.py` presses FLIP on posture firmware.

## Hardware ladder (needs Austin's go-ahead, camera check, 22 V stop)

1. Radio only, robot off: screen pages, buttons (page 4 shows NOW / BUTTONS?
   via the robot once on), SA/SD startup warnings.
2. Install the posture image (`./hop ota --via ble`, real secrets build).
   Robot on blocks, disarmed: telemetry, labels, CH3 idle detection, button
   presses reported as refused while SA is off.
3. On the floor: SA on arms both, SA off disarms; SD on → hop → SD off → quick
   laydown (both proven paths); a deliberate refused start (sticks held).
4. Recovery, supervised: self-right with SD off via FLIP from its back; then
   SD-on recovery from its back; lowering on the arms after a lowering fault.
5. Macros one at a time, flat first (WAVE, PUSH-UPS, WIGGLE, TWIRL, then JUMP
   at -0.9 rad), standing TWIRL/WIGGLE only after the standing-drive ladder.
