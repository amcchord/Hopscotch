# Current state — November 28, 2026

**Installed robot:** `8934b1e` (app0, lowering v14 + floor home v2, schema 14),
Bluetooth-only, `boot_health: marked_valid`. app1 holds `37fd407`. Every
tip-up first finds the floor; Forward = arm resting on it. Settings,
calibration and trim never rewritten.

**Physical status (Nov 28, carpet, Bluetooth):** actuators mapped
([map](../FIRMWARE.md#actuator-map-physically-verified-2026-11-28)). Floor
home v2: 2/2 stand-ups balanced; first complete v14 lowering (trial 6).
Rear-left acceleration fixed. Floor home v1 (Forward 0.05 rad high) rolled
away 2/2. After a crash, reboot before standing up: the tilt reading shifted
~4° until reboot once. Stop at 23 V resting (last 23.83 V).
[v14 evidence](../../evidence/balance-lower/handoff-v14-20261128/README.md).

**Core2 bridge:** flashed from `8e1ea48` (Core2 v1.1, CH9102 on
`/dev/cu.usbserial-5A490613411`); connects automatically at MTU 247, 15 ms.

**Next action:**
1. Self-righting from upside down (Austin's request): measure the arm-lever
   path with `scripts/link_self_right.py`, then a firmware maneuver.
2. Repeat stand-up + lowering to build a success rate on `8934b1e`.
3. Fast stand-up (CH6) speed/stability toward a "hop" and drive-away.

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
