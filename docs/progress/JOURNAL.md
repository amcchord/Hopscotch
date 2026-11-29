# Project journal

Older session records are preserved in the
[September archive](../archive/2026-09/JOURNAL.md). Read only the newest entry
for startup context; detailed investigations remain linked from CURRENT.

## 2026-11-29 — GX12 merged; laydown cancel and rebound hold; drive ladder 0.75 and 1.0

Austin: merge the GX12 branch; robot plugged back in, resume testing; fresh
battery mid-session. Branches: `codex/gx12-controls` merged to `main`
(`96b72af`, doc conflicts only); `codex/laydown-cancel` (`ef9ab3c` … records).
Installed `34e5aa9` in both slots (app0 active). Battery 23.6 → 23.2 V, swap,
25.05 → 24.8 V. [Evidence](../../evidence/standing-drive/drive-20261129/README.md).

- GX12 posture assumed RC loss hard-aborts balance; after a short stall SD
  could no longer lay the robot down. Posture now follows the ride-through.
- Laydown v16 (pre-commit fault → cancel) caused a runaway in drive-s075b: a
  forward wheel-limit fault late in the reach released the setpoint cap and the
  upright controller drove ~1.2 m forward into a fall near the cabinet. v16b
  cancels only an early backward disturbance (sigloss-4's case), keeps the cap,
  and aborts a cancel that chases the body; other faults abort as before.
- Laydown v17: the arms wait while the body is bounced off them (sigloss-5 fell
  at -151 °/s after a +49 °/s rebound). Since then 6/6 laydowns complete,
  second falls -98 to -124 °/s. Offline model unchanged (it does not rebound).
- Standing drive: the drive-mode rest limit cycle (0.3-0.7 rad/s) kept the
  pilot from ever re-arming after a >5° braking pause; a stopped, settled robot
  now leaves drive mode after 1 s. Stick 0.75 and 1.0 driven fully: stop peaks
  18-20.3 rad/s, max error 5.5°, no saturation. Trial waits for pilot ready.
- Checks: `check_project.sh` after each firmware change (host tests, both
  builds); 8 raw runs archived; dataset rebuilt (`validate-dataset` OK).
  `simulate_lowering.py` already failed its own `stale_feedback` assertion
  before these changes (the faster laydown completes before the injected fault).

Next: GX12 hardware ladder with Austin (RADIO_CONTROLS.md); then arm motion
while standing.

## 2026-11-28 — Standing drive ladder; signal loss lays the robot down (robot off)

Austin: continue the driving tests (battery re-installed; robot and camera
moved to mid-carpet); later chose "stop, then lay down" on signal loss.
Branch `codex/drive-tracking` (`1ba63ef` … `784583e`), merged to `main`.
Installed `784583e` (app1, `marked_valid`; app0 `9e468e7`). Battery
24.46 → 23.83 V. [Evidence](../../evidence/standing-drive/drive-20261128/README.md).

- Speed loop: P (k 3 → 4.5) left 6–64 % of the request; PI (ki 2, limit 3 rad)
  integrating only within 2 rad/s of the request reaches it without windup.
  Stick 0.3 and 0.5 (9.4 rad/s) tracked, max error 4.3°, zero saturation,
  laydowns complete. Pilot acceleration 6 → 10 rad/s² (a fitted model put
  this ahead of a lean feedforward). Pilot test bound fixed (fast braking).
- A > 300 ms Bluetooth stall hard-aborted balance and dropped the robot.
  Signal loss while standing now stops, holds and (1 s loss, 2 s settled,
  forced at 5 s) quick-lays down; laydowns ignore stale operator input; link
  revoke waits for idle (release/disarm/radio override still immediate);
  flat is relative to the floor-home reading. `scripts/link_signal_loss_trial.py`.
  Short stalls: 4/4 kept balancing. Long loss: 1/4 complete; 2 faulted in
  laydown preparation and fell (still the old outcome), 1 retract timeout (fixed).
- Saved-run metadata prints drive limits and the signal-loss rule from config
  for schema 14 (a run recorded before an upgrade but exported after would show
  the new values; trial scripts download first).
- Checks: `check_project.sh` passed after each firmware change (130 host tests,
  both builds); 10 raw runs archived, dataset rebuilt (`validate-dataset` OK).
  The GX12 rework is on `codex/gx12-controls` (separate session), **not merged**;
  its new model is already on the radio.

Next: cancel (not drop) a laydown that faults before commit; then the drive
ladder at 0.75 and 1.0.

## 2026-11-28 — GX12 posture controls, macro buttons, robot screen (offline + radio card)

Austin: SA a master arm/disarm, SD stand/lay with self-recovery (flat → stand
up, fallen → self-right and retry), buttons 1–6 as macros (Jump, Flip, Twirl,
…), sticks unchanged, a telemetry screen with a drawn robot, arm positions,
battery, IMU and faults. Branch `codex/gx12-controls` (worktree session);
[design](RADIO_CONTROLS.md).

- Firmware (header-only, not installed): `src/posture.h` turns SD into an
  intent (hop when flat, arm-lever self-right from its back, lower on the arms
  when propped after a fault, quick laydown on SD off; 3 stand / 2 self-right
  attempts, 1.5 s cool-down, GAVE UP until SD cycles, no new motion below
  22 V). SA (CH9) arms both groups; SA off hard-aborts and disarms at once.
  `src/macros.h`: six bounded, interruptible macros on CH3 with strict press
  decoding (stable idle → one level → two ticks). `main.cpp` feeds posture
  outputs to the existing balance/drive/arm controllers; balance code and
  pilot constants untouched.
- Telemetry: radio status 48 → 60 bytes (arm angles, posture, macro, rate,
  attempts, result); link `Status.posture` (242 bytes) and capability
  `POSTURE`. Host: `VirtualTransmitter` posture mode (`master_arm`, `stand`,
  `macro()`), emulator runs the real posture controller (`--legacy-controls`),
  `link_self_right.py` presses FLIP, `link_standup_trial.py` uses SD.
- Radio card (authorized): `hop.lua` v4.0 installed (`hop.luac` removed);
  `MODELS/model00.yml` CH3 = SW1–SW6 mix (was the unused left-stick
  throttle), buttons momentary outside groups, SA/SD startup warnings
  (`scripts/radio_model_controls.py`, CRLF kept). Backup with SHA-256s:
  `artifacts/radio-backup-2026-11-28-gx12-controls/` (private). Compatible
  with the installed robot firmware (same SA/SD channels; CH3 unused there).

Verification: native posture/macro tests, Lua tests on desktop Lua and the
retained 5.3.6 32-bit build, link emulator tests (posture and legacy);
`check_project.sh` passed (140 Python tests, all natives, robot BLE and Wi-Fi
builds, Core2 bridge build; example network header). `ci_local.sh` not run
(nothing pushed). Not verified: the GX12
parsing `SW1`–`SW6` mixer sources and screen/RF behaviour, any robot motion
(no install, robot off and charging). Production: radio SD card writes only.
Next: radio-only check, then install with Austin's go-ahead and run the
hardware ladder in RADIO_CONTROLS.md.

## 2026-11-28 — Pushed; standing-drive groundwork (robot off, charging)

Austin: commit and push everything; next is aggressive driving and arm motion
while standing. Local CI passed on `899572f` (fresh clone, both builds) and
`main` was pushed (`c571dab..899572f`); hop batch evidence now uses
repo-relative paths (the repository is public).

Offline, branch `codex/standing-drive`: standing drive now uses the same
200 ms operator-lapse tolerance as maneuvers (a single late Bluetooth frame
braked standing drive to zero and demanded 400 ms of centered sticks); the
raw freshness bit stays in telemetry. `scripts/link_drive_trial.py`: hop,
scripted forward/back/turn pattern scaled by `--stick`, quick laydown,
per-segment scoring (target vs measured velocity, balance error, saturation,
drift, lapses). Emulator dry run only; firmware built, **not installed**.

## 2026-11-28 — Hop reliability and quick laydown

Austin: make the hop "super reliable and stable"; then lay down quickly once
the arms touch. Branch `codex/hop-reliability` (`607166a` … `270d8a9`);
installed `270d8a9` (app1, `marked_valid`). Battery stop lowered to 22 V.
[Evidence](../../evidence/hop/reliability-20261128/README.md).

- `scripts/link_hop_batch.py`: repeated scored hops; 10 batches, 48/48 hops
  balanced and settled. Landing reference: stored trim unless the lying-flat
  estimate (flat + 90°) disagrees by > 1.5° (post-crash sensor shift); pure
  flat-referencing drifted with floor slope. Ease-out of the arm return made
  landings worse and was reverted. Last batch: landing error 0.36–0.46°,
  settled 3.5–3.9 s after the request.
- Laydown: first-load delay 100 → 40 ms (hop catches hit inside the window),
  catch rebound confirmed over 40 ms, post-catch wheel stop 8 rad/s².
- Quick laydown (CH6 HIGH): yield at first two-arm load, 1.2 rad/s return;
  4/4 then 4/4 complete, request → flat 3.4 s, then 2.54–2.60 s (peak
  117–128 °/s vs 140/150 guards). Normal laydown after hops stays 50–83 %.

Verification: lowering/floor-home/tip-up natives (replays fail on old code),
offline lowering screen per change, `check_project.sh` passed for each image.
Production: 11 BLE installs, ~50 hops, recoveries by arm walk-back (no drops).
Battery ~22.6 V. Not pushed.

## 2026-11-28 — On its back with the arms, and self-righted

Authorized by Austin ("use the arms to gently put the robot on its back").
Branch `codex/arm-lever`, `2c99b0b` installed (app1, `marked_valid`).
[Evidence](../../evidence/recovery/self-right-20261128/README.md).

- `link_self_right.py --to-back`: the arms lifted the nose to vertical, then
  the body fell backward 95 → 172° (391 °/s); not gentle (mirrored arms leave
  no support behind). Self-right from its back: controlled lift to vertical,
  ~6 s standing on its rear end, then a forward drop onto its wheels (337 °/s);
  upright and settled.
- Fixed the tilt filter's ±180° wrap (`complementaryTilt`): on its back the
  estimate had swept through 0 with zero rate. Identical in the balance range.

Verification: native wrap tests, `check_project.sh` passed. Production: one
BLE install, two lever maneuvers. Battery 23.40 V. Next: hand the self-right
over to balance at vertical (stand, then drive or lower), and the same for a
gentle to-back path.

## 2026-11-28 — Stand-up speed, tip-up abort lowering, self-right tool

Austin asked for stand-up speed toward a "hop", and for recovery after he
righted the robot. Branches `codex/self-right` (merged) and
`codex/fast-tip-speed`: `709884f` (fast tip 2.2 s / 2.6 rad/s), `78b5d5a`
(installed app0, `marked_valid`). [Speed evidence](../../evidence/fast-tip-up/speed-20261128/README.md).

- Fast tip-up (CH6) at 2.6 s: balancing 3.25 s after the request, calm.
  At 2.2 s: one abort 1.5 s in (`fast_tip_feedback_or_RC`, likely a late
  Bluetooth pilot frame), then a success at 3.27 s with a harder landing
  (settle 4.5 s, drift 1.28 rad). Both lowered normally afterwards.
- `78b5d5a`: a pilot lapse under 200 ms no longer fails a fast tip-up in
  progress; a tip-up fault with the body propped (8–100°) lowers it via
  ReturningArms at 0.5 rad/s instead of freezing. Not yet exercised.
- `scripts/link_self_right.py`: arm lever from upside down (CH4 nudge "+"
  presses the paddles into the floor), slow and monitored; emulator only,
  **not yet tried on the robot**. Trial script waits for balance idle
  before recovery/disarm and lowers at normal speed unless `--fast-lower`.

Verification: tip-up tests now follow the trajectory constants;
`check_project.sh` passed for each image. Production: three BLE installs,
three fast stand-up trials. Battery 23.65 V. Not pushed.

## 2026-11-28 — Floor home v2 and a complete v14 cycle

Austin righted the robot. `37fd407` (Forward = arm resting on the floor)
installed: trial 5 floor-homed, stood up (capture 85.9°), balanced 18 s, then
lowering preparation aborted on one +15.1 deg/s sample of the 6 ms rate filter
(vibration); the fixed host recovery walked the arms back from 52° to flat.
`8934b1e` requires the preparation rate limits for 40 ms (tilt/error/wheel
checks immediate). Trial 6: floor home 0.32 s, stand-up 10.2 s, balanced
19.8 s (RMS 0.14°), commit at 3.14 rad/s, peak 3.81, `lower_complete`.
Flat tilt read −6.2° before the install reboot and −2.3° after it at the same
pose: after a crash the accelerometer reading may shift until reboot.
Battery 23.83 V. `check_project.sh` passed; offline screen unchanged.

## 2026-11-28 — Floor-home reference regression; robot out of frame

Trial 4 on `8e4e46e` (robot righted by Austin, arms 0.6 rad up): floor home
worked, capture 79.7°, startup roll-away at up to 30 rad/s, out of camera
view toward the desk, fell; upside down, disarmed, 24.0 V
(`bal_20261129T012400Z_ble_v14c_trial4_rollaway.bal`). Both homed stand-ups
rolled away; all three natural-reference stand-ups balanced. v1 set Forward
0.05 rad above the detected push, so the lever (right) arm ended 0.02–0.03 rad
short and capture fell 1–3°. Also, flat tilt read −5.8° after the trial 3
crash (−3.9° all day): check the IMU mount. Branch `codex/floor-home-release`
eases each arm off after contact until it only rests on the floor (<0.12 Nm)
and uses that as Forward; native tests and `check_project.sh` pass; built,
**not installed**. Both slots hold v1 floor homing: no stand-ups (radio
included) until it is replaced. Next: retrieve and inspect the robot.

## 2026-11-28 — Lowering v14: rear acceleration, handoff settle, floor home

Scope: fix the lowering margin found in the first BLE stand-ups; Austin
authorized robot trials (no spotter) and asked for automatic arm floor-finding
and a 23 V battery stop. Branch `codex/lower-commit-margin`: `f09facf`,
`34809be`, `8e4e46e` (installed, app0, `marked_valid`), `4c1d591` (host).
[Evidence](../../evidence/balance-lower/handoff-v14-20261128/README.md).

- Root cause: rear-left RS05 (ID 30) intermittently ran at its ~20 rad/s²
  default acceleration (5 of 15 surveyed runs, both earlier BLE runs), so the
  upright controller reached ~6 rad/s before the lowering commit. Re-asserting
  write-only `ACC_RAD` after the verified current limit fixed it (2/2 runs
  symmetric; commit command back to 3.5 rad/s, 1.9 rad/s margin).
- Also: 200 ms post-commit settle on the 6 rad/s limit; 200 ms operator-input
  debounce in lowering (BLE frames >100 ms in ~0.2 % of samples); IMU timestamp
  read-order race; floor home before every tip-up; schema 14.
- Trials: trial 1 (`f09facf`) caught, then `lower_invalid_feedback` from an
  operator gap; my script then disarmed it propped at ~58°, dropping it.
  `34809be` refused every start (stale arm feedback after Speed setup).
  Trial 3 (`8e4e46e`) floor-homed correctly, then a startup roll-away and
  backward fall; my recovery nudge rolled it onto its back (script fixed).
  Robot left upside down, disarmed, 24.1 V. No complete v14 lowering yet.

Verification: native lowering/floor-home/motor-setup tests (replay fails on
v13), offline lowering screen 329/329 unchanged, `check_project.sh` passed
(`output/check_project_lower_v14d.log`). Production: three OTA installs over
BLE; motion trials as above; no settings, calibration or trim writes. Next:
right the robot, repeat stand-up + lowering on `8e4e46e`, then fast stand-up.

## 2026-11-28 — Actuator map and first Bluetooth stand-ups (carpet)

Scope: authorized by Austin — gentle motion over the Bluetooth link to map the
actuators, then stand up and balance. Austin lowered the GX12 arm switches and
kept the radio on as override; no spotter (camera only). Installed `cebe0ad`
(app1), unchanged. Branch `codex/actuator-map` (root checkout).

- Pre-existing saved run downloaded first: sha256 `655c4d2f…`, the run already
  verified earlier today.
- Mapping (`scripts/link_map_actuators.py`, video + snapshots): drive-only ±10 %
  throttle/steer pulses (~1.3 rad/s, 0.8 s), then arms-only CH4 nudges ±0.15 rad
  at slow speed. Throttle `+` moves toward the paddles (front); steering `+`
  turns right with 30/40 forward; nudge `+` raises both paddles, `−` presses
  them and lifts the nose 3.7° while only 20/30 roll. Tip-up video: arm 1
  (cream paddle) swings over, arm 2 (red) levers the body. Map in
  [FIRMWARE](../FIRMWARE.md#actuator-map-physically-verified-2026-11-28).
- **Host bug fixed:** `hoptools/link/protocol.py` `MOTOR_ROLES` labelled
  Status motors front_left/front_right/back_left/back_right, but the firmware
  sends `MotorRole` order FrontRight(10)/BackRight(20)/BackLeft(30)/FrontLeft(40).
  `hop link status` and JSONL role names before this fix are wrong for wheels;
  IDs were always right.
- Stand-up 1 (`bal_20261129T003734Z_ble_standup1_lowered.bal`, sha256
  `bdb8d841…`): normal speed, balancing at 8.8 s, settled 85.7°, 99.9 % within
  2° (RMS 0.39°), no saturation, drift max 3.2 rad; `lower_complete`.
- Stand-up 2 (`…003920Z_ble_standup2_lower_abort.bal`, `1e68d33b…`): balancing
  at 8.9 s, 31 s hands-off (RMS 0.17°); lowering failed 20 ms after commit,
  `lower_motion_limit`: rear-right wheel 6.08 rad/s > `abort_wheel` 6 (run 1
  peaked 5.70). Dropped from ~83° onto the arms, landed flat; all motors healthy.
  During forward-preparing the rear-left wheel lags its command (RMS 1.2–1.3 vs
  0.2–0.3 rad/s right); while balancing both track equally (≤0.18).
- Front wheels held ≤0.15 rad/s while balancing; rear 20/30 peaked 4.4/3.2.

Verification: protocol unit tests; emulator dry runs of both scripts; camera
sync of stand-up 1 (`output/camera/20261129T003734Z_standup-1`, private).
`telemetry/` regenerated (146 runs, `validate-dataset` OK).
`./scripts/check_project.sh` passed (130 Python tests, both firmware builds;
`output/check_project_actuator_map.log`). Production: robot motion only (arm/drive
pulses, two stand-ups); no firmware, settings, calibration or trim writes. Next:
fix lowering margin (wheel-limit during commit / left-rear lag), then standing
drive trials.

## 2026-11-28 — Test-area camera tools (UniFi Protect "Project Camera")

Scope: let agents see the test floor while commanding the robot and align
video with telemetry. Branch `codex/camera-tools` (worktree, then retired),
commit `d4fa5a6`, merged as `681a9b3`. A concurrent session's commit
`40edc88` had already picked up an early copy of `hoptools/camera/protect.py`;
`d4fa5a6` completes it.

- `hoptools/camera` + `./hop camera {status,snapshot,record,calibrate,frames,
  sync,stream-share}`; `./hop link watch --camera`. [Guide](../CAMERA.md).
- Clock: OSD seconds ticks give each recording's video→host offset (±0.05 s);
  capture-to-host latency 0.365–0.425 s over eight recordings (720p and 4K).
  Independent check: OSD second flips landed within ±60 ms of computed whole
  seconds. Telemetry `t_ms` maps per run by the lower envelope of arrival;
  `.bal` runs match JSONL records byte-for-byte.
- Hardening found while testing: ffmpeg outlived a `kill -9`ed recorder (now a
  bash lifeline finalizes it; macOS bash 3.2 `read -t` cannot tell timeout from
  EOF); 4K OSD box differs from 720p (per-size table); run splitting must keep
  file order.

Verification: live status/snapshot/records (medium and high), crash recovery,
emulator trial (stand-up, marker, lower, `.bal` sync: 228/228 records),
`link watch --camera` on the emulator, 20 new offline tests (127 Python tests
pass). After the merge, `./scripts/check_project.sh` passed from the root
checkout (host tests, both firmware builds; `output/check_project_camera.log`).
Production actions: with Austin's approval, created RTSPS `high`+`medium`
shares on Project Camera (Protect at 192.168.1.1); nothing else on Protect.
Moved the API key from `docs/protectkey.txt` (untracked) to ignored
`.secrets/protect_api_key`; `.secrets/` also in `.git/info/exclude`. No robot,
Core2 or motion operations. Not pushed. Next: point the camera at the robot's
trial spot before the first supervised trial; record trials with `--camera`.

## 2026-11-28 — Robot on Bluetooth: install, rollback, measurements, BLE-only

Authorized by Austin (motor power off; no backup required). Robot USB console
`/dev/cu.usbmodem2101`; starting image v13 (app0, Sep 20 build).

- Wi-Fi OTA of `366b093`: transfer verified, but the image **panicked at boot**
  (`reset_reason` 4). Boot-health rollback returned to v13 automatically. The
  on-flash core dump (read with esptool 4.8.1; 4.5.1 failed over S3 USB)
  showed `abort()` in `coex_enable` under `NimBLEDevice::init`: ESP-IDF needs
  Wi-Fi modem sleep with Bluetooth, and the firmware disabled it. Fixed in
  `b9faddb`; installed over Wi-Fi, `marked_valid`.
- Link checks: status/stream; RC take → granted, heartbeat revoke 1.04–1.15 s,
  release; log over BLE and `/api/log.bin` byte-identical (sha256 `655c4d2f…`).
  Fixed host `status()` returning a stale in-flight streamed frame.
- Robot-side DLE request (`40edc88`, installed over BLE: 14 KB/s, 161 rewinds):
  733 KB log 94 s → 37 s.
- Bluetooth-only default (`36ff017`, then `cebe0ad` adds Status `boot_health`),
  both installed over BLE: 34.6 / 23.3 KB/s, `pending_verify` → `marked_valid`
  visible in `hop link status`. Measurements (BLE + Wi-Fi → BLE only): ping avg
  66 → 42 ms (max 113 → 64); log 37 → 22 s; RC age median 16–19 → 14 ms, max
  72–87 → 46 ms; free heap 87 → 191 KB.
- A binary built before committing reported `40edc88a4+dirty`; `hop build` now
  refuses a binary whose embedded `HOPSCOTCH_GIT=` differs from the checkout.
- Timing: link streaming and RC control leave control/balance maxima at
  5.5 ms; each emergency disarm with unpowered motors raises the control-task
  max to 15–19 ms (CAN stop frames, 2 ms bounded timeouts; pre-existing).

No motion, arming, settings, calibration or LittleFS writes. Local CI before
each push. Next: STOP/override checks with a person, then powered disarmed tests.

## 2026-11-28 — Core2 bridge flashed and verified over USB

Device: M5Stack Core2 v1.1 (ESP32-D0WDQ6-V3 rev 3.1, 16 MB, CH9102 USB serial)
on `/dev/cu.usbserial-5A490613411`. Prior flash contents were read to local
`artifacts/core2-bridge/` before writing (not required; safe to delete).
Flashed `controller/` from `8e1ea48` with `pio run -d controller -e core2 -t
upload`; esptool verified all region hashes. The bridge answers `hello`
(`hopscotch-core2-bridge 1.0.0`, build `8e1ea48e`), `status` (`scanning`) and
`scan` (no Hopscotch advertiser yet, as expected); Austin confirmed the screen
shows BLE scanning.
Found and fixed: `hoptools` forced DTR/RTS low after opening the port, which
reset the Core2 on every command (measured: uptime back to 1 s, 221 decode
errors from the boot banner, first request lost). Leaving pyserial's defaults
keeps it running (uptime 22 → 24 s across commands). Robot untouched; no
motion. Next: robot firmware bring-up per CURRENT.

## 2026-11-28 — Bluetooth link, Core2 bridge, telemetry standard, boot rollback

Scope: development readiness for agent-driven closed-loop balance work.
Integrated on `codex/enhanced-dev`, fast-forwarded to `main`. Parallel task
branches (each in `worktrees/`, then retired): `codex/telemetry-format`,
`codex/core2-controller`, `codex/host-link`.

- Link protocol v1 (`lib/hoplink`, `hoptools/link/protocol.py`,
  [spec](../LINK_PROTOCOL.md)); C++↔Python byte vectors in tests.
- Robot: NimBLE peripheral on core 0 (`link_service`), portable session
  (`link_session`), radio-vs-agent arbiter (`rc_source.h`) ahead of all channel
  reads; live 240-byte samples and run events; `/api/log.bin`; boot-health
  rollback; git identity; BLE agent indicator on display and dashboard.
- Core2 bridge firmware (`controller/`) with latched STOP; `./hop` CLI and
  `RobotLink`/`VirtualTransmitter`; native emulator running the real session.
- HTF v1 telemetry decoder and `telemetry/` dataset: 144 runs from 185 files
  (41 duplicates merged, 1 interrupted capture unparsable); raw files untouched.
- An independent review found four bugs (healthy-image rollback after a log
  download, control inheritance by a new session, droppable disconnect event,
  same-tick take/release); all fixed with tests.

Verification: `./scripts/check_project.sh` passed from a clean tree (native
suites, 107 Python tests, radio, dashboard, robot build 41.9% flash / 19.2%
RAM, Core2 build 12.0% flash); log in ignored `output/check_project_final.log`.
CLI exercised against the emulator; `hop build` packaging verified.
Local clean-room CI (`scripts/ci_local.sh`: fresh clone, CI-owned envs,
example header) then found a timing-dependent failure: `RobotLink.ota()` sent
a Hello mid-session, which revokes agent control and disarms. Fixed in
`942cb53`; ci_local passed on it and again on the following journal commit (≈80 s each). It also showed that
PlatformIO in the shared `~/.platformio` rejects Python 3.14, so PlatformIO
environments use 3.13. GitHub Actions passed on `8cecb5e`. The hosted
workflow was then removed at Austin's request: CI is local only, and
`scripts/ci_local.sh` must pass before any push to `main`.
Not verified: anything on hardware (BLE throughput, coexistence, heap,
bootloader rollback, Core2 UI). No robot, Core2, handset, settings, firmware
deployment or motion operations occurred. Next: authorized hardware bring-up
per CURRENT.

## 2026-09-21 — Consolidate branches and reduce startup context

Integrated all ten development branch histories on `codex/project-cleanup`,
starting from the latest balance-lower state. Preserved 16 previously uncommitted
trial/analysis files in `326046f`. Conflicting cherry-picked work resolves to the
later v13 implementation; ESP32 source, dashboard and build configuration remain
unchanged from that baseline. Added the radio branch's Lua v3.1 fixes and tests.

Added AGENTS, WORKBOOK, a concise CURRENT, decisions, a docs index and one complete
offline check command. Moved dated reports and previous journals into the archive;
updated Markdown links and live operating commands. `.ignore` keeps bulky
evidence/raw telemetry/history out of default searches while preserving Git
tracking and stable replay paths.

Retired seven clean, integrated worktrees after moving and SHA-256-verifying
2,400 local private/support files (600,953,830 bytes). Local
`artifacts/README.md` and relocation manifests preserve package locations.
Removed duplicate dependencies/build caches; workspace storage fell from about
7 GB to 2.2 GB. Kept root build environments and all frozen recovery packages.

Validation and GitHub publication are recorded in the
[consolidation report](../archive/2026-09/CONSOLIDATION.md).
No robot, handset, settings, firmware deployment or motion operations occurred.
Next: follow CURRENT's bounded arm/wheel recovery investigation from `main`.
