# Hopscotch link protocol (v1)

A reliable, agent-friendly control and telemetry path that does not depend on
Wi-Fi. The robot (M5Stack AtomS3R, ESP32-S3) is a Bluetooth LE peripheral. An
M5Stack Core2 connected to the development computer by USB is the BLE central
and a mostly transparent bridge. Host tools (`./hop link ...`, `hoptools.link`)
speak to the robot through the bridge.

```text
host (hoptools) ──USB serial 921600, COBS packets──> Core2 bridge ──BLE GATT──> robot
                <──────────────────────────────────              <──────────
```

Source of truth: [`lib/hoplink/src/hoplink.h`](../lib/hoplink/src/hoplink.h)
(C++, both firmwares) and [`hoptools/link/protocol.py`](../hoptools/link/protocol.py)
(Python). `tests/test_hoplink_protocol.py` cross-checks them using vectors from
the native C++ test. Change both together and bump `PROTOCOL_VERSION` for any
incompatible change. All integers are little-endian; structs are packed.

## Link frames

A link frame is `[type u8][seq u8][payload 0..242]`, at most 244 bytes: exactly
one BLE write or notification at the preferred ATT MTU of 247. `seq` increments
per frame in each direction; receivers use it to count losses. Requests that
receive a `Result` are matched by `(for_type, for_seq)`.

GATT: service `a8f30000-5c1e-4b8e-9f2d-6b1f0d3c4a00`; RX characteristic
`…0001…` (central writes, write-without-response); TX characteristic `…0002…`
(robot notifies). Advertised name `Hopscotch`. One central at a time. The robot
streams 242-byte payloads only when the negotiated MTU is at least 247.

## USB serial packets (host ↔ bridge)

`COBS(chan u8 + body + crc16_le) + 0x00`, CRC-16/CCITT-FALSE over `chan + body`.

| chan | body |
| --- | --- |
| `0x00` | a link frame, forwarded verbatim in both directions |
| `0x01` | a UTF-8 JSON object for/from the bridge itself (≤240 bytes) |

Bridge commands (host → bridge, chan 1): `{"cmd":"hello"}`, `{"cmd":"status"}`,
`{"cmd":"scan","seconds":4}`, `{"cmd":"connect"}` (strongest advertiser of the
service, or `"addr":"aa:bb:…"`), `{"cmd":"disconnect"}`,
`{"cmd":"auto","enabled":true}` (automatic reconnect, default on).
Bridge events (chan 1): `{"evt":"hello","fw":…,"version":…,"proto":1}`,
`{"evt":"status","state":"idle|scanning|connecting|connected",…}`,
`{"evt":"scan","devices":[{"addr":…,"name":…,"rssi":…}]}`,
`{"evt":"connected",…}`, `{"evt":"disconnected","reason":…}`,
`{"evt":"stop_pressed"}`, `{"evt":"log","msg":…}`, `{"evt":"error","msg":…}`.

The bridge never needs the robot token. Its STOP control sends `Disarm`
(seq 0) directly to the robot and then latches: host `RcTake` requests are
dropped until a person presses B on the Core2. Bridge-originated frames always
use seq 0, so hosts number their own frames 1–255 and ignore replies for seq 0. When no host has requested status streaming, it
polls `StatusReq` at 2 Hz to drive its display; those replies are also
forwarded to the host.

## Session and authentication

1. Host sends `Hello`; robot replies `HelloRsp` with protocol/telemetry
   versions, firmware identity (`git_sha`, `build`, running `slot`),
   capabilities, the robot's CRSF channel map and a fresh 16-byte `nonce`.
2. Host sends `Auth` with `HMAC-SHA256(token, "hoplink-auth-v1" || nonce)`.
   `token` is `HOPSCOTCH_API_TOKEN` from the local `src/network_secrets.h`.
   Robot replies `Result` (`Ok` or `Unauthorized`); five failures disconnect.
3. Authentication lasts until disconnect or the next `Hello`, which starts a
   new session (streams stop; any link RC control is revoked). Unauthenticated peers may only use
   `Hello`, `Auth`, `Ping`, `StatusReq` and `Disarm` (stopping is always allowed).

## Messages

| Type | Dir | Payload | Reply / notes |
| --- | --- | --- | --- |
| `Hello` 0x01 | → | `Hello` | `HelloRsp` 0x81 |
| `Auth` 0x02 | → | 32-byte HMAC | `Result` |
| `Ping` 0x03 | → | host_ms, token | `Pong` 0x83 (+ robot_ms) |
| `StatusReq` 0x10 | → | — | `Status` 0x90 (242 bytes; robots before `posture` send 241, before `boot_health` 240) |
| `StreamCfg` 0x11 | → | status_hz (0–20), live_samples (0/1) | `Result`; then periodic `Status` / `LiveSample` |
| `RcTake` 0x20 | → | — | `RcState` 0xA0 |
| `RcRelease` 0x21 | → | — | `RcState`; disarms everything if the link was in control |
| `RcFrame` 0x22 | → | 16 × u16 CRSF channels (172–1811), counter, flags | none; ≥20 Hz while controlling |
| `Disarm` 0x23 | → | — | `Result`; also revokes link control |
| `Marker` 0x24 | → | — | `Result`; numbered event marker while balancing |
| `Note` 0x25 | → | 64-byte text | `Result`; same as `bal note` |
| `LogInfoReq` 0x30 | → | — | `LogInfo` 0xB0, or `Result` error |
| `LogRead` 0x31 | → | snapshot_id, offset, length ≤ 65536 | `LogData` 0xB1 × n then `LogDone` 0xB2 |
| `LogRelease` 0x32 | → | — | `Result`; frees the PSRAM copy |
| `OtaBegin` 0x40 | → | size, sha256 | `OtaAck` 0xC0 (next_offset 0) or `Result` error |
| `OtaData` 0x41 | → | u32 offset + ≤238 bytes | `OtaAck` at least every 4 KiB, or on a gap |
| `OtaEnd` 0x42 | → | — | `OtaResult` 0xC1, then reboot after 1 s |
| `OtaAbort` 0x43 | → | — | `Result` |
| `LiveSample` 0x91 | ← | u16 sample_index + raw 240-byte `BalanceSample` | 50 Hz while a run is recording |
| `RunEvent` 0x92 | ← | kind (started/ended/marker/log_saved), run_id, text | unsolicited |
| `Text` 0xF0 | ← | UTF-8 | diagnostics |

`Result.code`: 0 Ok, 1 Malformed, 2 Unauthorized, 3 Busy, 4 NotAllowed, 5 NoData,
6 BadArgument, 7 Failed, 8 Unsupported, 9 Timeout, 10 VersionMismatch.

## Control over the link (virtual transmitter)

The robot treats link control as a second RC source carrying the same 16 CRSF
channels as the GX12, so every existing arming rule, switch-low rearm, stand-up
trigger, standing-drive mapping and failsafe applies unchanged. `HelloRsp`
reports the robot's channel map; `hoptools.link.rc` names the controls.
Capability `POSTURE` (128) marks the [GX12 posture scheme](RADIO_CONTROLS.md):
the `arms_arm` slot (CH9) is then the master arm for both groups, the
`drive_arm` slot (CH10) the stand/lay intent, and CH3 (fixed) the macro
buttons; CH6/CH7/CH11 no longer start or lower anything. Without it the robot
uses the earlier group switches, CH7 select and CH11 taps.

- **Take control** only while both groups are disarmed, no motor is enabled,
  balance/maintenance/calibration/test/simulation are idle, the session is
  authenticated, a valid `RcFrame` arrived within 300 ms, the frame's arm
  switches are LOW, and the radio (if linked) has both arm switches LOW.
  Granting sets "rearm required": the link must send switches LOW before HIGH.
- **Freshness:** frames older than 300 ms make the active source "link down",
  which triggers the RC-loss failsafe shared with the GX12: drive emergency
  stop and arm hold when idle; while balancing the robot stops, holds, and
  after 1 s without fresh input lays itself down (quick laydown); a tip-up
  lowers on its arms. Standing drive additionally requires ≤100 ms age.
- **Revocation** (back to radio, all motors disarmed, rearm required): stale for
  1 s, BLE disconnect, a new session (`Hello` from any host, or lost
  authentication), `RcRelease` (it wins over an `RcTake` in the same control
  tick), `Disarm`, USB/web disarm, or **radio override** — while the radio is linked, any change of either radio arm switch
  (CH9/CH10: SA or SD) hands control back to the radio. Flick SA or SD on the
  GX12 to stop an agent. While balance is active, a staleness/disconnect/new-session
  revoke waits until the laydown leaves it idle (the link counts as down
  meanwhile, so a new session cannot drive); release, disarm and radio override
  never wait.
- Frames with any channel outside 172–1811 are rejected and counted.

## Telemetry

`Status` mirrors the Wi-Fi status snapshot (arming, RC source and freshness,
balance state, tilt/rate/setpoint, power, six motors, channels, timing) and
ends with `boot_health` (0 unknown, 1 valid, 2 pending_verify, 3 marked_valid,
4 rolling_back, 5 rollback_failed) and `posture` (bits 0–4 the posture state,
bits 5–7 the active macro; 0 from robots without `POSTURE`); receivers accept
shorter or longer payloads.
`LiveSample` carries the exact 240-byte `BalanceSample` record that the robot
stores for the saved run, so live and saved telemetry share one decoder
(`hoptools.telemetry.schema.decode_sample`). Indices restart at each
`RunEvent(started)`; gaps mean dropped notifications.

Saved runs download as the raw on-flash `BAL2` file (`LogInfo` reports size and
CRC-32). The same bytes are available over Wi-Fi as `GET /api/log.bin`. The host
verifies CRC-32 and the file's internal FNV-1a checksum, saves `<run>.bal`, and
converts it to the standard run bundle ([TELEMETRY_FORMAT](TELEMETRY_FORMAT.md)).
Reading flash requires the control-owned maintenance interlock (disarmed);
the robot copies the file to PSRAM, releases the interlock, then streams.

## Firmware update over the link

`OtaBegin` acquires the OTA maintenance interlock (the same one Wi-Fi OTA
uses: motors stopped and disarmed, CRSF UART suspended) and validates the size
against the inactive slot. Data is written strictly in order; a gap produces
`OtaAck(next_offset, code=Busy)` and the host resends from `next_offset`. The
host keeps at most 8 KiB unacknowledged. `OtaEnd` verifies size and SHA-256 and
calls `Update.end()`; the robot reboots into the new slot. Disconnect, `OtaAbort`
or 15 s of inactivity aborts and releases the interlock. New images boot in
"pending verify" state and are marked valid only after the boot health check
(see [WIFI_OTA](WIFI_OTA.md#boot-health-and-automatic-rollback)).
