# Current state — November 28, 2026

**Installed robot:** `270d8a9` (app1; lowering v14 + quick laydown v15, floor
home v2, fast tip 2.2 s, wrap-safe tilt filter, schema 14), Bluetooth-only,
`marked_valid`. app0 holds `b67618d`. Settings/calibration not rewritten; the
balance trim is learned and persisted by the firmware as designed.

**Physical status (Nov 28, carpet, Bluetooth):** hop (CH6 fast stand-up)
48/48 balanced and settled; on the installed trim rule 32/32, landing error
≤ 1°, settled ~3.5–5 s after the request
([hop evidence](../../evidence/hop/reliability-20261128/README.md)). Quick
laydown (CH6 HIGH at the lowering request) 8/8, request → flat 2.6 s; normal
laydown after hops 50–83 %. Self-right from its back works (hard final drop).
After a crash, reboot before standing up. Stop at 22 V resting (last ~22.6 V).

**Core2 bridge:** flashed from `8e1ea48` (Core2 v1.1, CH9102 on
`/dev/cu.usbserial-5A490613411`); connects automatically at MTU 247, 15 ms.

**Next action:** (robot off, battery charging)
1. Install `codex/standing-drive` (standing drive tolerates 200 ms link lapses).
2. Drive ladder with `scripts/link_drive_trial.py`: `--stick` 0.15 → 0.3 →
   0.5 → 0.75 → 1.0; advance while max error < 5° (pilot pause), no inner
   saturation and tracking holds. Then raise `BALANCE_PILOT_ACCEL` (6 rad/s²)
   and arm assist for aggressive starts/stops.
3. Arm motion while standing: operator CH4 → center-axis arm offset with the
   equilibrium schedule compensating (not yet implemented).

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
