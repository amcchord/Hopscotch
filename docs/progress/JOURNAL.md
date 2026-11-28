# Project journal

Older session records are preserved in the
[September archive](../archive/2026-09/JOURNAL.md). Read only the newest entry
for startup context; detailed investigations remain linked from CURRENT.

## 2026-11-28 — Core2 bridge flashed and verified over USB

Device: M5Stack Core2 v1.1 (ESP32-D0WDQ6-V3 rev 3.1, 16 MB, CH9102 USB serial)
on `/dev/cu.usbserial-5A490613411`. Prior flash contents were read to local
`artifacts/core2-bridge/` before writing (not required; safe to delete).
Flashed `controller/` from `8e1ea48` with `pio run -d controller -e core2 -t
upload`; esptool verified all region hashes. The bridge answers `hello`
(`hopscotch-core2-bridge 1.0.0`, build `8e1ea48e`), `status` (`scanning`) and
`scan` (no Hopscotch advertiser yet, as expected); Austin confirmed the screen
shows BLE scanning.
Found and fixed: `hoptools` forced DTR/RTS low after opening the port, which
reset the Core2 on every command (measured: uptime back to 1 s, 221 decode
errors from the boot banner, first request lost). Leaving pyserial's defaults
keeps it running (uptime 22 → 24 s across commands). Robot untouched; no
motion. Next: robot firmware bring-up per CURRENT.

## 2026-11-28 — Bluetooth link, Core2 bridge, telemetry standard, boot rollback

Scope: development readiness for agent-driven closed-loop balance work.
Integrated on `codex/enhanced-dev`, fast-forwarded to `main`. Parallel task
branches (each in `worktrees/`, then retired): `codex/telemetry-format`,
`codex/core2-controller`, `codex/host-link`.

- Link protocol v1 (`lib/hoplink`, `hoptools/link/protocol.py`,
  [spec](../LINK_PROTOCOL.md)); C++↔Python byte vectors in tests.
- Robot: NimBLE peripheral on core 0 (`link_service`), portable session
  (`link_session`), radio-vs-agent arbiter (`rc_source.h`) ahead of all channel
  reads; live 240-byte samples and run events; `/api/log.bin`; boot-health
  rollback; git identity; BLE agent indicator on display and dashboard.
- Core2 bridge firmware (`controller/`) with latched STOP; `./hop` CLI and
  `RobotLink`/`VirtualTransmitter`; native emulator running the real session.
- HTF v1 telemetry decoder and `telemetry/` dataset: 144 runs from 185 files
  (41 duplicates merged, 1 interrupted capture unparsable); raw files untouched.
- An independent review found four bugs (healthy-image rollback after a log
  download, control inheritance by a new session, droppable disconnect event,
  same-tick take/release); all fixed with tests.

Verification: `./scripts/check_project.sh` passed from a clean tree (native
suites, 107 Python tests, radio, dashboard, robot build 41.9% flash / 19.2%
RAM, Core2 build 12.0% flash); log in ignored `output/check_project_final.log`.
CLI exercised against the emulator; `hop build` packaging verified.
Local clean-room CI (`scripts/ci_local.sh`: fresh clone, CI-owned envs,
example header) then found a timing-dependent failure: `RobotLink.ota()` sent
a Hello mid-session, which revokes agent control and disarms. Fixed in
`942cb53`; ci_local passed on it and again on the following journal commit (≈80 s each). It also showed that
PlatformIO in the shared `~/.platformio` rejects Python 3.14, so PlatformIO
environments use 3.13. GitHub Actions passed on `8cecb5e`. The hosted
workflow was then removed at Austin's request: CI is local only, and
`scripts/ci_local.sh` must pass before any push to `main`.
Not verified: anything on hardware (BLE throughput, coexistence, heap,
bootloader rollback, Core2 UI). No robot, Core2, handset, settings, firmware
deployment or motion operations occurred. Next: authorized hardware bring-up
per CURRENT.

## 2026-09-21 — Consolidate branches and reduce startup context

Integrated all ten development branch histories on `codex/project-cleanup`,
starting from the latest balance-lower state. Preserved 16 previously uncommitted
trial/analysis files in `326046f`. Conflicting cherry-picked work resolves to the
later v13 implementation; ESP32 source, dashboard and build configuration remain
unchanged from that baseline. Added the radio branch's Lua v3.1 fixes and tests.

Added AGENTS, WORKBOOK, a concise CURRENT, decisions, a docs index and one complete
offline check command. Moved dated reports and previous journals into the archive;
updated Markdown links and live operating commands. `.ignore` keeps bulky
evidence/raw telemetry/history out of default searches while preserving Git
tracking and stable replay paths.

Retired seven clean, integrated worktrees after moving and SHA-256-verifying
2,400 local private/support files (600,953,830 bytes). Local
`artifacts/README.md` and relocation manifests preserve package locations.
Removed duplicate dependencies/build caches; workspace storage fell from about
7 GB to 2.2 GB. Kept root build environments and all frozen recovery packages.

Validation and GitHub publication are recorded in the
[consolidation report](../archive/2026-09/CONSOLIDATION.md).
No robot, handset, settings, firmware deployment or motion operations occurred.
Next: follow CURRENT's bounded arm/wheel recovery investigation from `main`.
