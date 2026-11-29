# Current state — November 29, 2026 (morning)

**Installed robot:** `34e5aa9` in both slots (app0 active; GX12 posture
controls, laydown v16b/v17, drive-mode handoff, schema 14), Bluetooth-only.
Settings/calibration not rewritten.

**Physical status (Nov 29, carpet, Bluetooth):** standing drive at stick 0.75
and 1.0 completes (stop peaks 20 rad/s, max error 5.5°, no saturation); hard
stops pause the sticks ~1-3.5 s until settled. Signal loss: short stalls ride
through, long loss lays down and disarms. Quick laydown with the v17 rebound
hold: 6/6 complete. The v16b backward cancel has not occurred on the robot yet.
Robot flat and disarmed on fresh battery (24.8 V); stop at 22 V resting.
[Evidence](../../evidence/standing-drive/drive-20261129/README.md).

**GX12:** firmware merged and installed; the radio already runs the matching
model and `hop.lua` v4.0 (CH3 macros, SA master arm, SD stand/lay). Not yet
exercised on the robot: run the hardware ladder in
[RADIO_CONTROLS.md](../RADIO_CONTROLS.md) with Austin at the radio.

**Next action:**
1. GX12 hardware ladder (SA arm/disarm, SD stand/lay, recovery, macros).
2. Arm motion while standing (operator CH4 → center-axis offset), not started.
3. Optional: retire the clean, merged `.claude/worktrees/gx12-controls-ff4857`.

**Open findings:** each standing stop from ≥ 0.75 stick first speeds up 60-85 %
(lean at release) — a softer release while still accelerating could cut it.
Quick-laydown second falls reach -124 °/s against a 150 abort.
`scripts/simulate_lowering.py` fails its `stale_feedback` assertion (stale case
scheduled after completion). Emergency disarm with unpowered motors stalls the
control task 15–19 ms. Bridge drops some writes under OTA load (rewinds).
No BLE pairing/encryption (application HMAC only). Bluetooth host→robot frames
occasionally stall (> 300 ms once on Nov 28).

**Test-area camera:** `./hop camera` (UniFi Protect "Project Camera");
images are private. [Guide](../CAMERA.md).

**Balance work carried forward:** see the
[arm/wheel recovery investigation](../../evidence/balance-recovery/rollaway-20260921/README.md);
`telemetry/CATALOG.md` summarizes every run.

**Security follow-up:** the Wi-Fi password appears in already-published
historical Git documentation. Coordinate credential rotation;
[details](../archive/2026-09/CONSOLIDATION.md#existing-credential-history).
