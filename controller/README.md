# Core2 BLE bridge

Firmware for an **M5Stack Core2** that sits on the development computer's USB
port and is the Bluetooth LE central for the Hopscotch robot. It gives agents
and host tools a control and telemetry path that does not depend on Wi-Fi.

```text
host (hoptools) ──USB serial 921600, COBS packets──> Core2 bridge ──BLE GATT──> robot
```

The bridge is deliberately thin. Link frames are forwarded unchanged in both
directions and the protocol logic lives on the robot and in the host tools, so
the bridge rarely needs reflashing. It has three jobs of its own:

- **Connection management:** scanning, connecting, automatic reconnect and the
  `CHAN_BRIDGE` JSON commands and events.
- **Local STOP:** a touch button that sends `Disarm` straight to the robot,
  whether or not a host is running.
- **Status display:** it reads the robot `Status` frames it forwards (it never
  changes them) and shows them on screen.

The protocol contract is [docs/LINK_PROTOCOL.md](../docs/LINK_PROTOCOL.md) and
[lib/hoplink/src/hoplink.h](../lib/hoplink/src/hoplink.h). The bridge uses that
header directly for framing, COBS, CRC and message layouts.

## Hardware

- An M5Stack Core2. Both the AXP192 and the AXP2101 (v1.1) revisions work: M5Unified
  detects the power chip.
- Wiring: one USB-C cable to the computer. Nothing else is needed. The bridge
  never needs the robot's API token.
- macOS port names: `/dev/cu.usbserial-*` (CP2104 boards) or
  `/dev/cu.wchusbserial*` / `/dev/cu.usbmodem*` (CH9102 boards).
  `pio device list` shows which one is present.

## Build and flash

```sh
pio run -d controller -e core2                                  # build only
./scripts/build_controller.sh                                   # same, with pio discovery
pio run -d controller -e core2 -t upload --upload-port /dev/cu.usbserial-XXXX
```

Pinned toolchain: `espressif32@6.7.0` (Arduino-ESP32 2.0.16, the robot's
toolchain), M5Unified 0.2.13, M5GFX at the robot's commit `53a7184`,
NimBLE-Arduino 1.4.3 and ArduinoJson 7.4.3. The shared `lib/hoplink` is
linked with `symlink://../lib/hoplink`. The bridge's own sources build with
`-Wall -Wextra -Werror`. `scripts/bridge_version.py` stamps the short Git SHA
into the firmware (a `+` suffix means modified tracked files). It appears in
the `hello` event and on the details page.

Flashing the bridge only touches the Core2. Its NVS holds just the last robot
address, and `pio run -d controller -e core2 -t erase` clears it.

The USB serial stream is binary. A text monitor shows nothing useful, so talk
to the bridge through `hoptools.link`.

## Screen and buttons

```text
HOPSCOTCH BRIDGE 1.0.0        host:ON      <- serial traffic in the last 2 s
BLE CONNECTED  Hopscotch                   <- idle / scanning / connecting / connected
    f4:12:fa:00:5c:01  rssi -61
    mtu 247  interval 7.50 ms
to robot    50/s   from robot   214/s
drop tx 0 rx 0  serial err 0  poll         <- "poll": bridge is polling StatusReq itself
DRIVE safe  ARMS safe  ctl radio           <- red if either group is armed
bal balancing    tilt -1.3 deg
batt 24.4V  radio up lq 100  rc fresh
wheel FL+0.5 FR-1.0 BL+0.0 BR-0.5          <- wheel velocity, rad/s
A/STOP=disarm  B=clear latch / reconnect  C=details
┌──────────────────── STOP ────────────────────┐
```

| Control | Action |
| --- | --- |
| Red **STOP** area, or touch button **A** | Sends `Disarm` (seq 0) to the robot at once. Emits `{"evt":"stop_pressed","sent":true\|false}` and vibrates briefly. If the write fails while connected, it retries for 0.5 s. STOP then **latches**: the bridge drops host `RcTake` requests (replying `{"evt":"error","msg":"STOP latched …"}`) so an agent cannot immediately retake control. The STOP area shows `STOP (latched: B)`. |
| Touch button **B** | If STOP is latched: clears the latch (a person acknowledges the stop). Otherwise reconnect: a live link is dropped and re-established immediately, or a connect attempt starts now. Also turns auto-reconnect back on. |
| Touch button **C** | Toggles between the main page and the details page. The details page shows totals, drops, events lost, the build SHA, the last disconnect reason, the remembered robot and the robot uptime. |

A, B and C are the three touch zones printed below the screen. The display
redraws at 5 Hz and only repaints text lines that changed. Robot status lines
dim and show `STALE` after 2 s without a `Status` frame.

## Behaviour

- **Scanning** is active, for the hoplink service UUID or a name starting with
  `Hopscotch`. Only robots are reported.
- **Automatic connect** is on at boot and after each drop, with backoff of
  0.25, 0.5, 1, 2, 4 and then 8 s. The backoff resets after a connection that
  lasted at least 10 s. The bridge prefers the last connected robot, which is
  stored in NVS, and otherwise picks the strongest signal after a 3 s scan.
- **Link setup:** MTU 247, LE data length 251, connection interval
  7.5–15 ms, latency 0, supervision timeout 4 s, then a subscription to TX
  notifications.
- **Robot to host:** notifications are copied by the NimBLE host task into a
  lock-free 128-frame queue (about 0.35 s at line rate). A separate task drains
  it to USB. If the queue is full, frames are dropped whole and counted as
  `rxdrop`. They are never truncated on the wire.
- **Host to robot:** frames are sent with write-without-response. If NimBLE
  is out of buffers, the bridge retries for up to 20 ms, then drops the frame
  and counts it in `txdrop`. When not connected, frames are dropped with a
  rate-limited `{"evt":"error","msg":"not connected"}`.
- **On disconnect:** robot frames that were already queued are delivered
  first, then `disconnected` is emitted. Events are always ordered after the
  frames queued before them.
- **Status polling:** if no host-driven `Status` (from `StreamCfg` or a host
  `StatusReq`) has arrived for 1 s, the bridge sends `StatusReq` (seq 0) at
  2 Hz. Those replies are forwarded to the host like any other frame.
- **Explicit disconnect:** `{"cmd":"disconnect"}` also turns auto-reconnect
  off until the next `connect`, `auto` or button-B request.

## Bridge JSON (`CHAN_BRIDGE`)

Commands: `{"cmd":"hello"}`, `{"cmd":"status"}`,
`{"cmd":"scan","seconds":4}` (1–30 s), `{"cmd":"connect"}` or
`{"cmd":"connect","addr":"aa:bb:cc:dd:ee:ff"}`, `{"cmd":"disconnect"}` and
`{"cmd":"auto","enabled":true}`. A bad command gets
`{"evt":"error","msg":...}`.

Events:

| Event | Fields |
| --- | --- |
| `hello` | `fw` (`hopscotch-core2-bridge`), `version`, `proto` (1), `build` (git SHA), `board` |
| `status` | see the table below |
| `connected` | `addr`, `name`, `rssi`, `mtu`, `itvl` (ms) |
| `disconnected` | `reason` (HCI code, e.g. 8 = supervision timeout, 19 = remote terminated; otherwise a NimBLE host code), `msg`, `local` (true if the bridge initiated it) |
| `scan` | `devices`: `[{addr,name,rssi,svc}]`, strongest first; `more`: count that did not fit |
| `stop_pressed` | `sent` |
| `log` / `error` | `msg` |

`status` fields:

| Field | Meaning |
| --- | --- |
| `state` | `idle`, `scanning`, `connecting` or `connected` |
| `addr`, `name` | current or target peer (connecting/connected) |
| `last` | remembered robot (idle/scanning) |
| `rssi`, `mtu`, `itvl` | link quality, ATT MTU, connection interval in ms (connected only) |
| `version` | bridge firmware version |
| `auto` | automatic reconnect enabled |
| `up` | bridge uptime, seconds |
| `tx` | frames written to the robot (host frames plus the bridge's own polls/STOP) |
| `rx` | notifications received from the robot |
| `txdrop` | host frames not delivered (not connected, longer than the MTU, BLE busy) |
| `rxdrop` | robot frames lost to a full queue |
| `derr` | serial packets rejected (COBS, CRC, length or unknown channel) |

Each event is at most 240 bytes. If counters ever get large enough, trailing
`status` fields are left out rather than exceeding that limit.

## Code layout

| File | Role |
| --- | --- |
| `src/main.cpp` | setup, silencing UART0 logging, task overview |
| `src/serial_link.*` | serial task: decode, forward, poll, drain |
| `src/ble_central.*` | NimBLE central: BLE task, GAP listener, writes, NVS |
| `src/bridge_commands.*` | ArduinoJson parsing (static arena) and dispatch |
| `src/bridge_runtime.*` | shared queues, counters and event posting |
| `src/ui.*` | display, touch buttons, STOP |
| `src/bridge_json.h`, `bridge_logic.h`, `host_link.h`, `spsc_ring.h`, `status_view.h`, `ble_addr.h` | pure C++ logic, unit-tested natively |

`tests/test_core2_bridge_native.cpp` covers the pure headers. That includes a
full host↔bridge path through `PacketDecoder` and `encodePacket` with 500
max-size frames, corrupted packets, a stalled host and an overloaded producer.
It runs from `scripts/check_balance_candidate.sh`.

## Troubleshooting

- **No serial port:** check the cable carries data. CH9102 boards on older
  macOS need the WCH driver.
- **Garbage or a decode error right after reset:** the ESP32 ROM prints a
  boot banner at 115200 baud before the firmware starts. The bridge then sends
  a lone `0x00` delimiter and a `hello` event, so the host decoder resyncs.
  Opening the port can reset the Core2 through the DTR/RTS auto-reset
  circuit; a fresh `hello` and a small `up` value right after opening mean
  that happened. Measured on a Core2 v1.1 (CH9102, macOS): opening with
  pyserial's defaults (both lines raised together by the OS) does **not**
  reset it; forcing DTR/RTS low after opening resets it every time.
  `hoptools` therefore leaves both lines at their defaults.
- **Stuck on `SCANNING` / "no robot found":** the robot firmware must
  advertise the hoplink service and must not already be connected to another
  central. `{"cmd":"scan"}` lists the Hopscotch candidates the bridge can see (other
  BLE devices are filtered out, so an empty list is normal until the robot
  advertises).
- **`mtu < 247` log:** the robot will not stream full 242-byte payloads.
  Status and live samples need the full MTU.
- **`txdrop` growing while connected:** the host is sending faster than BLE
  can carry, or frames are larger than the MTU. Look for `error` events.
- **`rxdrop` growing:** the USB side cannot keep up, or the host stopped
  reading. 921600 baud is about 370 full frames/s. Log download plus live
  samples is about 215/s.

## Verification status

Built and unit-tested on the host only. Behaviour on real hardware has not
been verified yet. That includes BLE throughput, reconnect timing, the touch
zones, vibration and the display layout.
