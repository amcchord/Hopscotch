# Hopscotch project map

ESP32-S3 firmware for a six-motor robot: four drive wheels, two arms, GX12/ELRS
control and experimental balancing. Telemetry, log download, OTA and
agent-driven closed-loop control use a Bluetooth LE link to an M5Stack Core2
USB bridge; the default robot build is Bluetooth-only (Wi-Fi is a fallback
environment, `m5stack-atoms3r-wifi`).

Start with [current state](docs/progress/CURRENT.md). The root checkout and
GitHub `main` are the integration baseline. Read only the records relevant to
the task; [the docs index](docs/README.md) routes deeper investigation.
Development goals: robust balance, arm motion while balancing, and jumping
while balancing, tested in closed loop over the Bluetooth link.

| Work | Entry points |
| --- | --- |
| Stand-up, balance, lowering | `src/balance_controller.*`, `balance_tip_up.h`, `balance_lower.h`, `balance_math.h`, `balance_pilot.h` |
| Drive, motors, RC | `src/drive_controller.*`, `motor_manager.*`, `robstride.*`, `crsf.*`, `main.cpp` |
| GX12 controls: SA master, SD stand/lay, recovery, macro buttons | `src/posture.h`, `src/macros.h`, [design](docs/RADIO_CONTROLS.md) |
| Bluetooth link (robot) | `src/link_service.*` (NimBLE), `link_session.*` (portable protocol), `rc_source.h` (radio vs agent), [protocol](docs/LINK_PROTOCOL.md) |
| Core2 bridge firmware | `controller/` ([README](controller/README.md)); shared header `lib/hoplink/` |
| Host tools / agent API | `./hop`, `hoptools/link/` (`RobotLink`, `VirtualTransmitter`), [agent testing](docs/AGENT_TESTING.md) |
| Telemetry | `src/balance_telemetry.h` (record), `hoptools/telemetry/` (decoder), `telemetry/CATALOG.md` (all past runs), [format](docs/TELEMETRY_FORMAT.md) |
| Test-area camera (UniFi Protect) | `./hop camera`, `hoptools/camera/`, [camera guide](docs/CAMERA.md); images are private |
| OTA (`./hop ota --via ble`), boot rollback; Wi-Fi fallback build + dashboard | `src/web_server.*`, `boot_health.h`, `network_safety.h`, `data/network.html`, `scripts/robot_wifi.py`, [OTA guide](docs/WIFI_OTA.md) |
| Radio display and model | `radio/SCRIPTS/TELEMETRY/hop.lua`, `scripts/radio_model_controls.py`, [radio guide](radio/README.md) |
| Architecture and hardware | [Firmware reference](docs/FIRMWARE.md), [protocol detail](docs/PROJECT.md) |

The 200 Hz balance task and control owner run on core 1; Wi-Fi, Bluetooth and
all formatting run on core 0. Only the control owner grants maintenance (flash
access) and chooses the active RC source. [Durable decisions](docs/progress/DECISIONS.md)
explain the constraints. Hardware truth comes from versioned release/trial
evidence, not a branch name, an emulator or a simulator result.

```sh
./hop --help                     # front door: link, wifi, telemetry, build, ota, emulator
./scripts/check_project.sh       # complete offline checks + both pinned firmware builds
./scripts/ci_local.sh            # same checks from a fresh clone of HEAD (local CI)
./scripts/build.sh               # robot build only (Bluetooth-only); never uploads
./scripts/build.sh m5stack-atoms3r-wifi   # fallback robot build with Wi-Fi
./scripts/build_controller.sh    # Core2 bridge build only
./hop emulator                   # virtual robot + bridge for trying host tools
./hop camera snapshot --width 1280   # see the test floor; record/sync video with telemetry
.venv/bin/python -m unittest discover -s tests -v
```

The existing `.venv` supplies analysis packages and pyserial; `.venv-pio`
supplies PlatformIO. See [development setup](docs/DEVELOPMENT.md) for a fresh
checkout and checks. Device commands and recovery live in [the OTA guide](docs/WIFI_OTA.md)
and [agent testing](docs/AGENT_TESTING.md).

`src/`, `lib/`, `controller/`, `hoptools/`, `data/`, `radio/`, `scripts/` and
`tests/` are active development. `evidence/` and `telemetry_logs/` retain raw
research data byte-exact at stable paths; `telemetry/` is the derived,
regenerable standardized dataset. `docs/archive/` holds dated reports and old
journals. `output/` is reproducible scratch output; `artifacts/` holds private
retained packages. Neither belongs on GitHub. Use the local artifact index for recovery.
