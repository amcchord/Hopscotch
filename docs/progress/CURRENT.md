# Current state — November 28, 2026

**Installed robot:** `8e4e46e` (app0, lowering v14, schema 14), Bluetooth-only,
`boot_health: marked_valid`. app1 holds `34809be`. Every tip-up now finds the
floor with both arms first. Settings, calibration and trim never rewritten.

**Physical status (Nov 28, carpet, Bluetooth):** actuators mapped
([map](../FIRMWARE.md#actuator-map-physically-verified-2026-11-28)). Natural
Forward reference: stand-up 3/3. Floor-homed v1 (`8e4e46e`): 0/2, both startup
roll-aways (Forward 0.05 rad too high). Rear-left acceleration fixed (2/2).
No complete v14 lowering yet. **Robot is upside down out of camera view**
after trial 4; flat tilt read −5.8° (was −3.9°): inspect the IMU mount.
**Do not stand up (radio included) until `codex/floor-home-release` is
installed.** Stop testing at 23 V resting (last 24.0 V).
[v14 evidence](../../evidence/balance-lower/handoff-v14-20261128/README.md).

**Core2 bridge:** flashed from `8e1ea48` (Core2 v1.1, CH9102 on
`/dev/cu.usbserial-5A490613411`); connects automatically at MTU 247, 15 ms.

**Next action:**
1. Retrieve and inspect the robot (arms, paddles, IMU mount); confirm flat tilt.
2. Install `codex/floor-home-release` (Forward = arm resting on the floor), then
   repeat stand-up + lowering with `scripts/link_standup_trial.py`.
3. Startup roll-away margin; then fast stand-up (CH6) toward a "hop".

**Open findings:** emergency disarm with *unpowered* motors stalls the control
task 15–19 ms (six CAN stop frames × 2 ms bounded transmit timeout; pre-existing,
balance task unaffected) — confirm it vanishes with motor power on. The bridge
drops some host→robot writes under OTA load (recovered by rewinds; up to 161
per update) — a bounded retry in the bridge would smooth throughput. No BLE
pairing/encryption (application HMAC only; unauthenticated `Disarm` by design).
Bluetooth pilot frames exceed the 100 ms standing-drive freshness in ~0.2 % of
samples (max 143 ms): expect brief standing-drive pauses until the bridge's
host→robot drops are fixed.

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
