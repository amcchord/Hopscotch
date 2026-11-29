# Current state — November 28, 2026

**Installed robot:** `78b5d5a` (app0, lowering v14, floor home v2, fast tip
2.2 s / 2.6 rad/s, schema 14), Bluetooth-only, `boot_health: marked_valid`.
app1 holds `709884f`. Tip-up faults with the body propped lower it on the arms.
Settings, calibration and trim never rewritten.

**Physical status (Nov 28, carpet, Bluetooth):** actuators mapped
([map](../FIRMWARE.md#actuator-map-physically-verified-2026-11-28)). Floor
home v2: normal stand-up 2/2, fast 2/3 (one operator-freshness abort, since
debounced); first complete v14 lowerings. Fast tip 2.2 s balances 3.3 s after
the request but lands harder than 2.6 s
([speed](../../evidence/fast-tip-up/speed-20261128/README.md)). After a crash,
reboot before standing up (tilt reading shifted ~4° once). Stop at 23 V
resting (last 23.65 V).

**Core2 bridge:** flashed from `8e1ea48` (Core2 v1.1, CH9102 on
`/dev/cu.usbserial-5A490613411`); connects automatically at MTU 247, 15 ms.

**Next action:**
1. Self-right: place the robot on its back and try `scripts/link_self_right.py`
   (camera on, slow lever); then make it a firmware maneuver.
2. Stand-up speed: repeat 2.2 s for a success rate; then design a dynamic
   ("hop") stand-up that hands over to balance mid-rotation.
3. Standing drive at ~10 % stick from a fast stand-up.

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
