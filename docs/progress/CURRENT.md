# Current state — November 28, 2026

**Development baseline:** `main` adds the Bluetooth link stack on top of the
September consolidation: robot NimBLE peripheral with agent "virtual
transmitter" control, M5Stack Core2 USB bridge (`controller/`), host library and
`./hop` CLI, raw `BAL2` log download over Wi-Fi and Bluetooth, boot-health OTA
rollback, firmware git identity, and the standardized telemetry dataset
(`telemetry/`, 144 runs). [Journal](JOURNAL.md) has the validation record.
Balance, lowering and motor-control algorithms are unchanged.

**Last verified robot:** still lowering v13 / fast stand-up v2, source
`7c32bd7a6e48e641345a7fbc067a11d46a0643bf`, app0, telemetry schema 13.
[Release identity and checks](../../evidence/lowering-v13-integration/README.md).
The Bluetooth firmware has been built and tested offline only (native tests,
emulator, both PlatformIO builds); **nothing has been flashed**. No robot,
Core2, handset, settings or motion operations occurred.

**Core2 bridge:** flashed November 28 from `8e1ea48` (Core2 v1.1, CH9102,
16 MB) and verified over USB: `hello`, `status`, `scan`; screen shows BLE
scanning. Opening the port no longer resets it (DTR/RTS left at defaults). Its
radio is unproven until the robot advertises.

**Next action — robot bring-up (needs task authorization):**
1. Attach the robot (USB) or confirm Wi-Fi OTA.
2. Save the robot's current run, then install the new robot firmware: USB, or
   Wi-Fi OTA of `./hop build` output (`./hop ota --via wifi`). Support and
   disarm the robot first.
3. Confirm `/api/info` `git_sha` and `boot_health` → `marked_valid`;
   `./hop link status`; Core2 STOP; GX12 arm-switch override; heartbeat loss;
   `./hop link log` vs `./hop wifi log` byte-identical; Bluetooth OTA of the
   same image; measured BLE throughput and `min_free_heap`.
Only then attempt supervised agent-driven balance trials
([agent testing](../AGENT_TESTING.md), [balance testing](../BALANCE_TESTING.md)).

**Unverified on hardware:** BLE throughput/MTU/DLE, Wi-Fi + BLE coexistence
under load, heap headroom, rollback with the installed bootloader, Core2 UI on
both board revisions (only the v1.1 has been flashed).

**Balance work carried forward:** fast stand-up failed twice
(`bailout_angle_error`); the slow comparison later failed lowering
(`lower_wrong_direction`). Review that comparison and the
[arm/wheel recovery investigation](../../evidence/balance-recovery/rollaway-20260921/README.md)
before a bounded recovery prototype. `telemetry/CATALOG.md` now summarizes every
past run. Do not reset trim based only on the failed run.

**Other open items:** Wi-Fi OTA remains slow
([timing analysis](../archive/2026-09/OTA_THROUGHPUT_2026-09.md)); Lua v3.1
handset runtime unconfirmed ([record](../archive/2026-09/RADIO_HANDOFF.md));
Bluetooth has application-level HMAC auth but no BLE pairing/encryption, and
unauthenticated `Disarm` is accepted by design.

**Security follow-up:** the Wi-Fi password appears in already-published historical
Git documentation (removed from current files). Coordinate credential rotation;
[details](../archive/2026-09/CONSOLIDATION.md#existing-credential-history).
