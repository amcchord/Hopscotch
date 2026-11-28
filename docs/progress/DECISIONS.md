# Durable decisions

- **One integration baseline.** Root and GitHub `main` contain completed work.
  Short-lived branches/worktrees isolate changes; merge and retire them after
  verification. September 2026 branch tips are retained as archive tags.
- **A short entry point.** AGENTS → WORKBOOK → CURRENT → newest journal entry.
  Detailed reports and raw evidence are opt-in. Keep current installation and
  next action in CURRENT rather than copying them into every guide.
- **Retain experimental evidence at stable paths.** Tests and replay scripts
  depend on telemetry/evidence filenames. Keep raw captures byte-exact and in
  Git; use `.ignore` to exclude bulk data from default searches. Historical
  reports live in `docs/archive/`. Reconsider external data storage only if clone
  size becomes a measured problem; this cleanup does not rewrite Git history.
- **Preserve the control boundary.** Balance/control own motion on core 1;
  networking formats bounded snapshots on core 0. Flash/file maintenance needs
  control-owned disarmed permission. Core separation alone does not make flash
  safe during motion. [Design](../WIFI_OTA.md#control-isolation).
- **Separate simulated, tested and installed.** Models are uncertain screens.
  Freeze and validate combined firmware once, then separately authorize device
  changes and record exact image/slot and preserved telemetry. A successful
  host test or one physical run is not a reliability claim.
- **Private recovery remains local.** Configured binaries contain credentials;
  never publish them. Preserve frozen packages and full-flash/radio backups
  before retiring checkouts. Use the local artifact index for relocated paths.
- **Bluetooth is the agent link; the Core2 stays a dumb bridge.** Wi-Fi proved
  too unreliable for closed-loop work. An M5Stack Core2 on USB is a BLE central
  that forwards link frames verbatim; protocol logic lives on the robot
  (`src/link_session.*`, portable and natively tested) and in `hoptools`, so
  the bridge rarely needs reflashing. Reconsider if a direct host BLE stack
  becomes reliable enough to remove the extra hop. [Protocol](../LINK_PROTOCOL.md).
- **Agent control is a virtual transmitter, not a new command path.** The link
  carries the same 16 CRSF channels as the GX12 into the unchanged arming,
  rearm, trigger and failsafe code. New maneuvers (arms while balancing,
  jumping) should first be expressed as channels/flags both sources can drive.
  Takeover requires disarmed + authenticated + switches low; any radio arm
  switch change, 1 s staleness, disconnect, release or disarm revokes and
  disarms. `Disarm` is accepted without authentication; the Core2 STOP latches
  until a person clears it. Revisit before unsupervised testing.
- **One telemetry record, one decoder.** The 240-byte `BalanceSample` is the
  live stream record and the saved-run record; the raw `BAL2` file is the
  canonical download over both Wi-Fi (`/api/log.bin`) and Bluetooth.
  `hoptools.telemetry` decodes everything (including historical CSV layouts)
  into HTF v1 bundles. Raw captures stay byte-exact; `telemetry/` is derived and
  regenerable. Change the record only with a schema bump and decoder update.
- **New OTA images must prove health.** Images stay pending-verify until 15 s of
  healthy control ticks plus Bluetooth or Wi-Fi; otherwise the bootloader or
  firmware returns to the previous slot. Marking writes flash, so it happens only
  under the disarmed maintenance interlock. This is a boot safety net, not a
  substitute for supervised physical trials.
