# Hopscotch

Firmware and tooling for an ESP32-S3 robot with four drive wheels, two arms,
RadioMaster GX12/ELRS control and experimental balancing — plus a Bluetooth LE
link through an M5Stack Core2 so an agent on this computer can run closed-loop
tests with live telemetry.

**Start development:** [project map](WORKBOOK.md) → [current state](docs/progress/CURRENT.md).
The current-state record distinguishes source code from the last verified robot
installation and identifies unresolved physical behavior.

```sh
./hop --help                 # link / wifi / telemetry / build / ota / emulator
./scripts/check_project.sh   # offline tests and both pinned firmware builds
./scripts/build.sh           # robot build only
```

| Part | Where |
| --- | --- |
| Robot firmware (M5Stack AtomS3R) | `src/`, `platformio.ini` |
| Core2 Bluetooth bridge firmware | [`controller/`](controller/README.md) |
| Link protocol (shared C++/Python) | [`docs/LINK_PROTOCOL.md`](docs/LINK_PROTOCOL.md), `lib/hoplink/`, `hoptools/link/` |
| Agent closed-loop testing | [`docs/AGENT_TESTING.md`](docs/AGENT_TESTING.md) |
| Telemetry format and all past runs | [`docs/TELEMETRY_FORMAT.md`](docs/TELEMETRY_FORMAT.md), [`telemetry/CATALOG.md`](telemetry/CATALOG.md) |

[Development setup](docs/DEVELOPMENT.md) · [Hardware and architecture](docs/FIRMWARE.md) ·
[OTA, boot rollback and recovery](docs/WIFI_OTA.md) · [Physical test procedure](docs/BALANCE_TESTING.md) ·
[Radio display](radio/README.md) · [Documentation index](docs/README.md)

Historical reports, experiment evidence and raw telemetry remain versioned but
are excluded from default searches; read specific records through the
documentation index. Credentials, configured binaries, private backups and
generated output stay local.

MIT licensed. See [LICENSE](LICENSE).
