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
- **The robot is Bluetooth-only by default.** Measured on the robot
  (2026-11-28), dropping Wi-Fi removed coexistence airtime sharing: 733 KB log
  download 37 s → 22 s, OTA 18 → 23–35 KB/s, ping average 66 → 42 ms, RC frame
  age p95 ~55 → 39 ms, free heap 87 → 191 KB. Coexistence also forces Wi-Fi
  modem sleep. Austin found 2.4 GHz Wi-Fi spotty. `m5stack-atoms3r-wifi` stays
  buildable (checked) for dashboards or LAN OTA; revisit if a Wi-Fi-only need
  returns or the bridge becomes unreliable. USB remains the recovery path.
- **Camera video is private evidence on the host clock.** Trial video comes from
  the Protect RTSPS stream recorded locally (the Integration API cannot export
  footage), timed by the camera's burned-in clock against host arrival, so it
  shares `host_time` with link telemetry. Images show the home: they stay in
  ignored `output/` or private `artifacts/`, never in Git or shared channels,
  and tools touch only `Project Camera`. Reconsider if a dedicated, non-home
  camera or hardware sync (LED/strobe) replaces it. [Camera](../CAMERA.md).
- **Forward comes from the floor, not from arming.** Every tip-up first moves
  each arm down until its torque shows floor contact and sets Forward 0.05 rad
  above it (`balance_floor_home.h`). Arming position is not trusted: after an
  abort the arms can rest off the floor. Hosts must never disarm a robot
  propped on its arms; walk the arms back first. Reconsider if absolute arm
  encoders or a mechanical home stop make the reference independent of setup.
- **Hardware health is immediate; operator loss lays the robot down.** A
  motor/IMU/arming fault, an arm-switch disarm, STOP or a radio override aborts
  at once. Signal loss while standing (link or GX12; Bluetooth stalls exceeded
  300 ms on 2026-11-28 and the old hard abort dropped the robot) instead stops
  the drive request, holds balance, and after 1 s without fresh input runs the
  quick laydown; a laydown in progress no longer aborts on stale input, and a
  tip-up lowers on its arms. A staleness/disconnect link revoke waits until
  balance is idle. Reconsider if a laydown proves less safe than a fall
  somewhere (e.g. near an edge) or the link becomes reliably sub-100 ms.
- **Only an early backward disturbance cancels a laydown.** Before commit
  the upright controller still owns the wheels: a backward tip with the arms
  less than 1 rad out (sigloss-4) returns them at 1 rad/s, keeps the reach's
  setpoint cap and keeps balancing; requests wait 1.5 s and a signal-loss
  retry needs its settled time again. Forward departures, wheel limits and
  later reaches abort as before (the robot drops onto the deployed arms): on
  2026-11-29 a v16 cancel of a forward wheel-limit fault at 1.67 rad released
  the cap and the controller ran the robot 1.2 m forward into a fall. Hardware
  faults and anything after commit still abort. Reconsider with evidence that
  a later cancel can be recovered without chasing the body.
- **A failed stand-up lowers itself.** A tip-up fault with the body propped
  on its arms returns them slowly (0.5 rad/s) so the body comes down under
  control; host scripts wait for balance idle before any disarm. Maneuvers in
  progress tolerate a 200 ms operator lapse; starting one needs fresh input.
  Reconsider with a lower-latency link or a dynamic stand-up that never rests
  on the arms.
- **Hop landing trusts the learned trim unless a sensor shift is evident.**
  The stored trim is used unless the lying-flat estimate (flat + 90°) differs
  by more than 1.5°; flat readings carry floor slope, the trim goes stale after
  crashes. Reconsider with a slope-independent attitude reference.
- **Quick laydown yields, it does not hold.** With CH6 HIGH (and always from
  the GX12 SD switch) the arms give way as soon as both bear load and the body
  rides down on them (rigid catches bounced). Normal laydown keeps the
  confirmed two-arm catch. Descents did approach the 140/150 °/s guards (every
  quick laydown bounces 16-49 °/s off the first contact; sigloss-5 fell at
  -151 °/s), so since v17 the arms wait while the body is lifted off them.
  Reconsider if second falls still exceed ~-130 °/s.
