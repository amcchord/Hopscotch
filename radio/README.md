# Hopscotch radio display and model

Target: GX12, 128×64 monochrome, EdgeTX 2.11 API. Two pieces live on the radio:

- `SCRIPTS/TELEMETRY/hop.lua` (**v4.0**), a receive-only telemetry screen. Select
  `hop` in a model telemetry screen (already selected in screen 2 of `RM-GX12`).
- The model mapping for the [posture controls](../docs/RADIO_CONTROLS.md): SA
  master arm (CH9), SD stand/lay (CH10), buttons SW1–SW6 encoded on CH3, SA/SD
  startup warnings. `scripts/radio_model_controls.py check|apply` reproduces it
  on `MODELS/model00.yml`; the model file itself stays on the radio and in
  private backups, never in Git.

Roller / ENTER advances pages; long RTN leaves telemetry. The script never
writes model data or channels and sends no commands. Haptics can be disabled
with `HAPTIC = false` near the top.

| Page | Content |
|---:|---|
| 1 HOPSCOTCH | Side view of the robot: body tilted as measured, both arms at their angles (left solid with a bar paddle, right dotted with a square paddle) on the floor line. Battery (`!` below 22 V), tilt, IMU, armed groups (`D:` drive, `A:` arms, `WT` arming), SD stand/lay, active macro or retry count. Title: faults first, then the robot's posture label |
| 2 POSE + POWER | Tilt, error, rate, arm angles, motor IQ, max temperature, IMU / balance fault |
| 3 SIX MOTORS | Enabled / off / fault / lost per motor |
| 4 CONTROLS | SA/SD state, the six buttons (inverse = usable now), last macro result, posture state; BUTTONS? UPDATE MODEL when the robot never sees the CH3 idle level |
| 5 RUN + EVENTS | Last run end reason, recent changes (labels, arming, macro results) |
| 6 RADIO LINK | LQ, RSSI, power, TX battery |
| 7 DIAGNOSTICS | Version, packet counts and ages; hold ENTER to toggle 1 Hz CSV logging to `/LOGS` (off at load, 600 rows max) |

Monochrome EdgeTX omits the `table` library and its `math` has no
trigonometry: the drawing uses its own sine approximation. Tests restrict
production code to that environment (`tests/radio/edgetx_mono.lua`).

Readings hold their last valid value for five seconds (an asterisk marks a
held value); robot status shows HOLD after 1.5 s without a new packet and
ROBOT DATA LOST after 3 s. Fault, arming and IMU flags are immediate. Robots
without the pose block (48-byte status) still show the earlier drive/arms
lines; Basic pages work from standard sensors alone.

## Updating the radio

Robot OTA does not touch the radio. With the GX12 in USB storage mode
(`/Volumes/NO NAME`):

1. Back up every file you change to a private, ignored location (for
   example `artifacts/radio-backup-<date>/`, with SHA-256s).
2. Copy `SCRIPTS/TELEMETRY/hop.lua` to the card and delete the radio-generated
   `hop.luac` so the radio recompiles it. Never install bytecode compiled on
   the computer.
3. Model: `scripts/radio_model_controls.py apply <card>/MODELS/model00.yml out.yml`,
   review the diff (CRLF line endings are kept), copy `out.yml` over the card
   file, then `check` it. Compare against newer radio edits first.
4. Eject the volume. On the radio: check the SA/SD startup warning and page 4.

2026-11-28: v4.0 and the model mapping were installed (backup
`artifacts/radio-backup-2026-11-28-gx12-controls/`, local index in
`artifacts/README.md`). Not yet checked on the radio's screen or over RF.

Host tests: `bash scripts/check_radio_telemetry.sh` (C++-encoded fixtures fed to
the production Lua; `HOP_LUA_BIN` / `HOP_LUAC_BIN` select a Lua 5.3 32-bit
build like EdgeTX's). Protocol and history: [RADIO_TELEMETRY.md](../docs/RADIO_TELEMETRY.md).
