# Current state — November 28, 2026

**Installed robot:** `cebe0ad` (app1), Bluetooth-only default build,
`boot_health: marked_valid`. app0 holds `36ff017`. Balance, lowering and motor
algorithms are unchanged from v13 (`7c32bd7`). Settings, calibration and trim
were never rewritten.

**Physical status (Nov 28, carpet, over Bluetooth):** actuators mapped and
verified ([map](../FIRMWARE.md#actuator-map-physically-verified-2026-11-28)).
Normal-speed stand-up worked 2/2 (balancing ~8.9 s, settled 85.7°, RMS
0.17–0.39°). Supported lowering worked 1/2: run 2 aborted at commit with
`lower_motion_limit` (rear-right 6.08 rad/s vs 6.0 limit) and dropped onto its
arms undamaged. [Journal](JOURNAL.md).

**Core2 bridge:** flashed from `8e1ea48` (Core2 v1.1, CH9102 on
`/dev/cu.usbserial-5A490613411`); connects automatically at MTU 247, 15 ms.

**Next action:**
1. Lowering margin: the rear-left wheel lags during forward-preparing (RMS
   1.2–1.3 rad/s vs 0.2–0.3 right), pushing the right wheel near the 6 rad/s
   commit limit. Fix in firmware (emulator/sim first) before relying on it.
2. Standing drive at ~10 % stick with `scripts/link_standup_trial.py` as the
   base; Core2 STOP and GX12 override checks still untested with a person.

**Open findings:** emergency disarm with *unpowered* motors stalls the control
task 15–19 ms (six CAN stop frames × 2 ms bounded transmit timeout; pre-existing,
balance task unaffected) — confirm it vanishes with motor power on. The bridge
drops some host→robot writes under OTA load (recovered by rewinds; up to 161
per update) — a bounded retry in the bridge would smooth throughput. No BLE
pairing/encryption (application HMAC only; unauthenticated `Disarm` by design).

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
