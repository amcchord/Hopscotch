# Current state — November 28, 2026

**Installed robot:** `cebe0ad` (app1), Bluetooth-only default build, installed
over Bluetooth and `boot_health: marked_valid`. app0 holds `36ff017` (same
code minus the Status `boot_health` field). Balance, lowering and motor
algorithms are unchanged from v13 (`7c32bd7`); their physical behavior with this
firmware is **not yet verified**: every check so far ran with motor power off.
Settings, calibration and the saved run on LittleFS were never rewritten.

**Core2 bridge:** flashed from `8e1ea48` (Core2 v1.1, CH9102 on
`/dev/cu.usbserial-5A490613411`); connects automatically at MTU 247, 15 ms.

**Verified on hardware (motors unpowered, robot disarmed):** authenticated
status and streaming; saved-run download over Bluetooth byte-identical to
Wi-Fi; take-control granted, 300 ms/1 s heartbeat revoke (1.05 s), release;
Bluetooth OTA ×4; automatic rollback after a boot panic, later images marked
valid. Bluetooth-only: ping avg 42 ms, 733 KB log in 22 s, OTA 23–35 KB/s, RC
frame age median 14 / max 46 ms, free heap 191 KB.
[Journal](JOURNAL.md) has details.

**Next action (needs task authorization and a person at the robot):**
1. Test Core2 STOP (latch, B to clear) and GX12 arm-switch override with the
   transmitter in hand.
2. With motor power on and the robot supported: arm over the link, confirm
   standing-still telemetry and disarm paths; then a supervised stand-up per
   [balance testing](../BALANCE_TESTING.md) and [agent testing](../AGENT_TESTING.md).

**Open findings:** emergency disarm with *unpowered* motors stalls the control
task 15–19 ms (six CAN stop frames × 2 ms bounded transmit timeout; pre-existing,
balance task unaffected) — confirm it vanishes with motor power on. The bridge
drops some host→robot writes under OTA load (recovered by rewinds; up to 161
per update) — a bounded retry in the bridge would smooth throughput. No BLE
pairing/encryption (application HMAC only; unauthenticated `Disarm` by design).

**Test-area camera:** `./hop camera` (UniFi Protect "Project Camera") gives
snapshots, recordings and telemetry-aligned frames (±0.05 s); `./hop link
watch --camera` records beside telemetry. Images are private. The view was
re-aimed during setup: confirm the trial spot is in frame. [Guide](../CAMERA.md).

**Balance work carried forward:** fast stand-up failed twice
(`bailout_angle_error`); the slow comparison later failed lowering
(`lower_wrong_direction`). Review it and the
[arm/wheel recovery investigation](../../evidence/balance-recovery/rollaway-20260921/README.md)
before a bounded recovery prototype; `telemetry/CATALOG.md` summarizes every run.

**Security follow-up:** the Wi-Fi password appears in already-published historical
Git documentation (removed from current files). Coordinate credential rotation;
[details](../archive/2026-09/CONSOLIDATION.md#existing-credential-history).
