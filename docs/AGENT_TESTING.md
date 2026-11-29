# Closed-loop testing over the Bluetooth link

How a script or LLM agent drives Hopscotch through the Core2 BLE bridge:
read state, take RC control, stand up, mark, drive, lower, record telemetry and
download the saved run. Wire format: [LINK_PROTOCOL](LINK_PROTOCOL.md). Code:
`hoptools/link/` (`RobotLink` in `client.py`, `VirtualTransmitter` in `rc.py`)
and the `./hop` CLI.

Physical trials need authorization for the task and a person at the robot.
Read [BALANCE_TESTING](BALANCE_TESTING.md) first. Run every new script against
the emulator before the robot.

## Setup

1. Flash the Core2 with the bridge firmware and plug it into this computer. The
   robot advertises as `Hopscotch`; the bridge connects and reconnects by itself.
2. Token: `HOPSCOTCH_API_TOKEN` in the environment, or the local
   `src/network_secrets.h` (`--secrets-file` to point elsewhere). It is never printed.
3. Port: auto-detected when exactly one CP210x/CH9102 USB serial device is
   present. Otherwise pass `--port /dev/cu.…` or set `HOPSCOTCH_BRIDGE_PORT`.
4. Check:

   ```sh
   ./hop link bridge status       # bridge firmware, BLE state, RSSI, MTU
   ./hop link status              # robot identity, slot, state, flags, motors
   ./hop link ping --count 10
   ```

Add `--json` to any `hop link` command for one machine-readable JSON object
(`{"ok": false, "error": …, "type": …}` and exit status 1 on failure).

## Emulator first

```sh
./hop emulator                     # prints --port socket://127.0.0.1:PORT; token test-token
HOPSCOTCH_API_TOKEN=test-token ./hop link status --port socket://127.0.0.1:PORT
```

The emulator (`tests/link_emulator.cpp`) runs the real firmware `LinkSession`
and RC arbiter with simulated motors, balance, flash and OTA. A stand-up takes
1 s of `tipping_up`, then `balancing`; a second execute tap lowers for 1 s;
each run leaves a saved BAL2 log. Options: `--saved-log` (start with a run),
`--drop-every N` (lose every Nth LogData/LiveSample notification),
`--start-disconnected`, `--legacy-controls` (firmware before posture). By
default it runs the real posture state machine (`src/posture.h`) with
simulated motion; the emulator-only `"tilt": -170` in the `sim` command places
the idle robot on its back. Simulate the GX12 with the emulator-only bridge
command `link.conn.bridge_command({"cmd": "sim", "radio_link": 1,
"radio_drive": 0, "radio_arms": 0}, "log")`. Python code can use
`hoptools.link.emulator.Emulator()` as a context manager (`emu.url`).

## Safety model

- **The radio wins.** While the GX12 is linked, any change of CH9 or CH10
  (SA master arm, SD stand/lay on posture firmware; arms/drive switches before)
  returns control to the radio and disarms everything (`RcState`
  `revoked_radio_override`). Flick SA or SD to stop an agent.
- **Core2 STOP** sends `Disarm` straight to the robot; no host involved. It
  then latches: the bridge refuses `RcTake` (bridge `error` event) until a
  person presses B on the Core2, so an agent cannot immediately retake control.
- **Freshness.** The transmitter sends 50 Hz. A frame older than 300 ms is
  "link down" and triggers the normal RC-loss failsafe (drive emergency stop,
  arm hold); standing drive also needs frames ≤100 ms old. A balancing robot
  instead stops and holds, and after 1 s without fresh input lays itself down
  (quick laydown); a tip-up lowers on its arms. After 1 s stale (or BLE
  disconnect) control is revoked and all motors disarmed — once balance is
  idle. A hung or killed script therefore fails safe: idle within 0.3–1 s,
  standing within about 4 s. `scripts/link_signal_loss_trial.py` exercises it.
- **Release disarms.** Leaving `with VirtualTransmitter(...)` for any reason
  (normal exit, exception, Ctrl-C, interpreter exit) stops the frames, then
  sends `RcRelease` and `Disarm`. If the robot is balancing, that is a hard
  abort: it drops. Always support the robot, and call `tx.lower()` yourself
  when you want a supported stand-down (example below).
- **Taking control** requires: authenticated, both groups disarmed, no
  balance/maintenance/calibration/test/simulation, fresh link frames with arm
  switches LOW, and (if the radio is linked) radio arm switches LOW. Otherwise
  `take_control()` raises `ControlDenied` with `.reason_name`
  (`denied_armed`, `denied_no_frame`, `denied_switches_high`,
  `denied_radio_armed`, `denied_busy`, `denied_unauthorized`).
- **Same rules as the radio.** The robot sees the virtual transmitter as a
  second GX12, so arming needs switches LOW before HIGH, and the trigger
  channels keep their meaning. On posture firmware (HelloRsp capability
  `POSTURE`, [controls](RADIO_CONTROLS.md)) `tx.arm()` raises the master switch
  (both groups), `tx.stand_up()` turns SD on (the robot hops; `retry=True`
  lets it recover and retry by itself, the default lowers SD after a failed
  attempt), `tx.lower()` turns SD off (quick laydown), and
  `tx.macro("twirl")` presses a macro button (CH3; raises `ControlDenied` if
  the robot refuses it). `tx.posture` says which scheme is in use. On older
  firmware the helpers use the CH7/CH11 rules below:
  CH11 (execute) held 3 s with arms disarmed enters calibration, so execute and
  CH12 are only pulsed and anything HIGH longer than 0.5 s is forced LOW; with
  CH7 high a single CH11 tap requests tip-up ~0.5 s later and a second tap
  within 0.5 s force-engages, so taps are spaced ≥0.6 s; when not balancing
  CH11/CH12 edges are arm jump/move triggers, so `tx.mark()` uses the link
  `Marker` message, which the robot refuses unless balancing.
- `./hop` never takes RC control. Only scripts do, explicitly.

## Minimal experiment

```python
import time
from hoptools.link import RobotLink, VirtualTransmitter
from hoptools.link.record import JsonlRecorder

PORT = None            # Core2 auto-detect; "socket://127.0.0.1:PORT" for the emulator

with RobotLink(PORT) as link:
    link.connect()                                   # bridge, BLE, Hello (version check), Auth
    link.note("agent: stand, mark, gentle drive")    # stored with the next run
    link.stream(status_hz=10, live=True)             # Status 10 Hz + 50 Hz LiveSamples during runs
    with JsonlRecorder(link, "output/trial.jsonl"), VirtualTransmitter(link) as tx:
        tx.take_control()                            # LOW frames, RcTake; raises ControlDenied
        tx.arm()                                     # both groups; waits for the flags
        tx.stand_up()                                # CH7 high + one CH11 tap; waits for 'balancing'
        try:
            tx.mark()                                # numbered marker, e.g. right before a push
            tx.drive(0.10, 0.0)                      # throttle, steering in [-1, 1]
            time.sleep(1.0)
            tx.drive(0.0, 0.0)
            time.sleep(0.5)
        finally:
            if tx.in_control and link.status().balance_state == 2:
                tx.lower()                           # supported stand-down; waits for idle
        tx.disarm()
    # Frames stopped, control released, Disarm sent.
    path = link.download_log()                       # telemetry_logs/bal_<UTC>Z_ble.bal, verified
    print(path, link.last_transfer["sample_count"], "samples;", link.stats.as_dict())
```

Ready-made versions (each records camera video, telemetry JSONL and the saved run):

```sh
.venv/bin/python scripts/link_map_actuators.py output/<dir>   # ~10% drive pulses, slow ±0.15 rad arm nudges, self-limiting
.venv/bin/python scripts/link_standup_trial.py standup-N --hold 20   # normal stand-up, hands-off hold, supported lowering
.venv/bin/python scripts/link_hop_batch.py LABEL --trials 6 --fast-lower   # repeated scored hops + quick laydown
.venv/bin/python scripts/link_drive_trial.py LABEL --stick 0.15            # hop, drive pattern while standing, quick laydown
.venv/bin/python scripts/link_self_right.py LABEL [--to-back]              # arm lever off/onto its back
```
All refuse to start at or below 22 V and never disarm a robot propped on its arms.

Useful pieces:

- `link.status()` → `protocol.Status` (`.to_dict()` names flags, motors, state).
  `link.wait_status(predicate, timeout)` polls until a condition holds.
- Live telemetry: `link.live.get(timeout)`, `.drain()`, `.iter(duration=…)`
  or `.add_callback(fn)` (callbacks run on the reader thread; keep them short).
  `sample.index` restarts each run; `link.stats.live_gaps` counts dropped
  notifications, `link.live.dropped` counts queue overflow. `sample.decode()`
  uses `hoptools.telemetry.schema.decode_sample` when installed, else a
  minimal fallback (`t_ms`, `state`, `roll`, `roll_rate`, `setpoint`, `marker`).
- Run events: `link.events` (`started`, `marker`, `ended`, `log_saved`);
  control changes: `link.rc_states`, `tx.in_control`, `tx.revoked`.
- Raw channels: `tx.set(arm_nudge=0.3)`, `tx.set(balance_select="mid")`,
  `tx.pulse("execute")`, `tx.set_raw(channel, value)`. Names come from the
  robot's `HelloRsp` channel map.
- Errors (`hoptools.link.errors`): `LinkError` base; `AuthError`,
  `RobotRefused(code, text)`, `ControlDenied`/`ControlRevoked`
  (`.reason_name`), `LinkTimeout`, `LinkDisconnected`, `LinkClosed`,
  `LogIntegrityError`, `ImageError`, `OtaError`. After a BLE drop,
  A Hello (`connect()`, `reconnect()`, `say_hello()`) starts a new robot session and
  revokes link control, so never call them while a transmitter is in control.
  `link.reconnect()` re-authenticates and restores streaming; control must be
  taken again.

## Recording and saved runs

```sh
./hop link watch --live --seconds 30 --jsonl output/run.jsonl   # status, events, raw samples
./hop link log --bundle                  # verified .bal + standard run bundle
./hop wifi log --output run.bal          # same bytes via GET /api/log.bin
./hop telemetry ...                      # python -m hoptools.telemetry
```

JSONL lines carry `kind` (`sample`, `status`, `event`, `rc_state`, `bridge`)
and `host_time`; samples keep the exact 240-byte record as `raw` hex beside
the decoded fields. Saved-run downloads need the robot disarmed. They are
checked for size, CRC-32 and the BAL2 FNV-1a sample checksum, written
atomically, and never overwrite a file. Bluetooth and Wi-Fi produce identical
`.bal` files. Summarize with `hoptools.telemetry`
(`balfile.read_bal(path.read_bytes())`, `bundle.bundle_from_file`); see
TELEMETRY_FORMAT for the run fields.

## Camera

The test floor is on camera. `./hop camera snapshot --width 1280` shows it
now; `./hop link watch --live --camera` records video beside the telemetry;
`cam.record()` wraps a scripted trial; `./hop camera sync DIR` and
`./hop camera frames DIR --events` line frames up with samples, markers and
notes on one clock (±0.05 s). Images are private: they stay in ignored
`output/`. See [CAMERA](CAMERA.md).

## Firmware

```sh
./hop build                      # ./scripts/build.sh, then output/firmware/<sha>[-dirty]/{firmware.bin,manifest.json}
./hop ota --via ble              # newest package; or FIRMWARE [--manifest M]; --via wifi uses robot_wifi.py
```

Link OTA validates the image like `scripts/robot_wifi.py` (ESP header, SHA-256
trailer, optional manifest), requires an idle disarmed robot, keeps ≤8 KiB
unacknowledged, recovers gaps and lost acks, and aborts on Ctrl-C. Success
means the robot rebooted, reconnected and reported the other slot. The bridge
link does not report the image digest, so use `./hop wifi status` or the Wi-Fi
deploy path when you need digest-level proof. There is no automatic boot
rollback: inspect before retrying. Firmware uploads are device writes and need
authorization for the task.

## Troubleshooting

- `No Core2 bridge found`: check the cable, then `--port`. Several matches:
  pass `--port` or set `HOPSCOTCH_BRIDGE_PORT`.
- `bridge did not connect`: robot off or out of range; `./hop link bridge scan`.
- `AuthError … rejected`: the token differs from the robot's build.
- `ControlDenied denied_no_frame`: transmitter frames are not arriving (link
  unauthenticated or too slow).
- `ControlRevoked`: the radio, STOP, a disarm, a stale link or a disconnect
  took control back. Re-check the robot, then `take_control()` again.
