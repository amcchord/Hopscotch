# Documentation index

Read [WORKBOOK](../WORKBOOK.md) and [CURRENT](progress/CURRENT.md) first.

| Need | Read |
| --- | --- |
| Build and checks | [DEVELOPMENT](DEVELOPMENT.md) |
| Hardware, architecture, module map | [FIRMWARE](FIRMWARE.md) |
| Protocol and detailed design reference | [PROJECT](PROJECT.md) |
| Wi-Fi, log download, OTA, boot rollback, recovery | [WIFI_OTA](WIFI_OTA.md) |
| Bluetooth link (robot ↔ Core2 bridge ↔ host) | [LINK_PROTOCOL](LINK_PROTOCOL.md), [Core2 bridge](../controller/README.md) |
| Agent closed-loop testing over the link | [AGENT_TESTING](AGENT_TESTING.md) |
| Test-area camera: snapshots, video, telemetry sync | [CAMERA](CAMERA.md) |
| Telemetry format, decoder and standardized history | [TELEMETRY_FORMAT](TELEMETRY_FORMAT.md), [dataset](../telemetry/README.md) |
| Physical trial workflow | [BALANCE_TESTING](BALANCE_TESTING.md) |
| Current lowering policy | [V13](BALANCE_LOWER_V13_2026-09.md) |
| GX12 controls (SA master arm, SD stand/lay, macro buttons) | [RADIO_CONTROLS](RADIO_CONTROLS.md) |
| GX12 display and protocol | [RADIO_TELEMETRY](RADIO_TELEMETRY.md), [radio README](../radio/README.md) |
| Latest work / durable constraints | [JOURNAL](progress/JOURNAL.md), [DECISIONS](progress/DECISIONS.md) |
| Past releases and investigations | [Historical index](archive/README.md) |

Experiment READMEs in `evidence/` explain their raw files and reproduction
limits. Start with a specific case linked from CURRENT or a historical report.
The 1,500+ line `telemetry_logs/TUNING_HISTORY.md` is research history, not
startup context. `OtherProjects/` contains upstream motor references, not
another application to develop.
