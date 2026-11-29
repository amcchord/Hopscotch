# Current state — November 28, 2026 (night)

**Installed robot:** `784583e` (app1; standing-drive PI + pilot accel 10,
signal-loss stop/hold/laydown, flat relative to floor home, schema 14),
Bluetooth-only, `marked_valid`. app0 holds `9e468e7`. Settings/calibration
not rewritten.

**Physical status (Nov 28, carpet, Bluetooth):** hop 48/48; quick laydown
from a settled stand reliable. Standing drive tracks at stick 0.3 and 0.5
(9.4 rad/s), max error 4.3°, no saturation. Short link stalls (≤ 1 s) now
keep balancing; a long loss lays the robot down, but 2 of 4 such laydowns
faulted in preparation and fell
([evidence](../../evidence/standing-drive/drive-20261128/README.md)). Robot
was left on its back, off; self-right first. Stop at 22 V resting (last 23.8 V).

**GX12:** the radio already runs the reworked model and `hop.lua` v4.0 (CH3 =
macro buttons, SA master arm, SD stand/lay); the firmware for it is on
unmerged `codex/gx12-controls` (worktree `.claude/worktrees/gx12-controls-ff4857`).
Do not drive the robot from the GX12 until that branch is merged and installed.

**Next action:**
1. Laydown faults before commit (prepare/reach) cancel instead of dropping:
   arms back to Forward at a bounded speed, keep balancing, retry after settling
   (`LowerPhase::Canceling`). Then rerun `scripts/link_signal_loss_trial.py`.
2. Drive ladder at `--stick 0.75` and `1.0` (accel 10), then braking/turn rates.
3. Review and merge `codex/gx12-controls`; install; check the radio on the robot.
4. Arm motion while standing (operator CH4 → center-axis offset), not started.

**Open findings:** emergency disarm with *unpowered* motors stalls the control
task 15–19 ms (six CAN stop frames × 2 ms bounded transmit timeout; pre-existing,
balance task unaffected) — confirm it vanishes with motor power on. The bridge
drops some host→robot writes under OTA load (recovered by rewinds; up to 161
per update) — a bounded retry in the bridge would smooth throughput. No BLE
pairing/encryption (application HMAC only; unauthenticated `Disarm` by design).
Bluetooth host→robot frames occasionally stall: ~0.2 % exceed 100 ms, and one
stall exceeded 300 ms on Nov 28 (signal strength −85 to −91 dBm median).

**Test-area camera:** `./hop camera` (UniFi Protect "Project Camera") gives
snapshots, recordings and telemetry-aligned frames (±0.05 s); `./hop link
watch --camera` records beside telemetry. Images are private. The view
now covers the trial spot (robot ~3 m out on carpet). [Guide](../CAMERA.md).

**Balance work carried forward:** fast stand-up failed twice
(`bailout_angle_error`); the slow comparison later failed lowering
(`lower_wrong_direction`). Review it and the
[arm/wheel recovery investigation](../../evidence/balance-recovery/rollaway-20260921/README.md)
before a bounded recovery prototype; `telemetry/CATALOG.md` summarizes every run.

**Security follow-up:** the Wi-Fi password appears in already-published historical
Git documentation (removed from current files). Coordinate credential rotation;
[details](../archive/2026-09/CONSOLIDATION.md#existing-credential-history).
