# Standardized balance telemetry (HTF v1)

Every balance run recorded in this repository, decoded into one format: the
[Hopscotch Telemetry Format](../docs/TELEMETRY_FORMAT.md) (HTF v1). Generated
by `hoptools.telemetry` from the raw captures, which stay untouched in
`telemetry_logs/` and `evidence/`. Do not edit files here by hand.

## Use

- `CATALOG.md`: one table row per run, newest first. Start here.
- `catalog.jsonl`: the same, one JSON object per line (machine-readable).
- `runs/<run_id>/run.json`: metadata, config snapshot, summary statistics,
  events with `t_ms`, heuristic outcome (with `outcome_basis` and `confidence`),
  quoted operator notes with their source path, and provenance (paths, sha256).
- `runs/<run_id>/digest.csv`: ~10 Hz, 18 key columns; a whole run fits in a prompt.
- `sources.jsonl`: every scanned file and what happened to it.

```sh
python -m hoptools.telemetry summarize telemetry/runs/<run_id>      # text summary
python -m hoptools.telemetry decode telemetry_logs/<file>.wire -o output/telemetry/decoded
```

```python
from hoptools.telemetry import load_file
run = load_file('telemetry_logs/bal_20260921T030552Z_slow_comparison_wifi.wire')
run.column('roll')        # canonical names = current firmware CSV export names
```

## Regenerate and check

```sh
python -m hoptools.telemetry build-dataset            # rewrite telemetry/ (deterministic, byte-identical reruns)
python -m hoptools.telemetry build-dataset --full     # also write full-rate bundles to output/telemetry/runs/
python -m hoptools.telemetry validate-dataset         # rebuild in a temp dir and compare
```

Run these from the repository root with Python 3.9+ (standard library only).

## Full-rate samples

Full-rate `samples.csv` files are **not committed**: together they are 69.0 MB,
which would push this directory past the ~30 MB budget. `build-dataset --full` regenerates
complete bundles (`run.json`, `digest.csv`, `samples.csv`) into ignored `output/telemetry/runs/`.
Each `run.json` records `provenance.samples_csv_sha256`, the SHA-256 of the exact
`samples.csv` the decoder produces, so regenerated files can be checked.

## Contents

- Files scanned: 309 (`.csv`, `.wire`, `.serial`, `.bal` under `telemetry_logs/` and `evidence/`).
- Balance telemetry files decoded: 224.
- Distinct runs: 183; duplicate copies merged: 41 (a `.wire`/`.serial` and its cleaned `.csv`, re-exports of the same stored run, evidence copies).
  Duplicates are detected by identical decoded rows; every copy is listed in the run's provenance.
- Committed size (runs + catalogs, excluding this README): 7.6 MB.

Runs by source layout:

| layout | runs |
| --- | ---: |
| apr08 | 4 |
| apr09a | 2 |
| apr09b | 31 |
| apr11a | 1 |
| apr11b | 4 |
| apr12a | 3 |
| apr12b | 4 |
| apr12c | 12 |
| apr12d | 19 |
| bal2_schema13 | 2 |
| bal2_schema14 | 37 |
| device_export | 31 |
| jul02 | 33 |

Outcome labels (heuristic):

| outcome | runs |
| --- | ---: |
| balancing_at_log_limit | 20 |
| ended_other | 1 |
| ended_with_tilt_error | 4 |
| fell | 43 |
| lowering_aborted | 21 |
| lowering_complete | 26 |
| never_balanced | 4 |
| stopped_while_balanced | 64 |

## Files that could not be decoded

These look like balance telemetry but fail an integrity check. They are not in the catalog.

- `telemetry_logs/bal_20260913_225425_rs05-startup-fix-assisted.failed.serial`: incomplete transfer: '[Balance] --- End of log ---' marker missing (it announced the same 5648-sample dump as `telemetry_logs/bal_20260913_230816_rs05-startup-fix-assisted.serial`, which decoded successfully)

## Files skipped as not balance telemetry

Matched the scanned extensions but contain no balance log (no `t_ms` column).

- not balance telemetry: CSV header 'file,sha256,rows,balance_rows,motor_mode,end_reason,possible_capacity_cutoff,balance_elaps' has no t_ms column (simulation, model or analysis table) (1 file):
  - `evidence/balance-review/historical-inventory.csv`
- not balance telemetry: CSV header 't_s,left,right,left_velocity,right_velocity,ready' has no t_ms column (simulation, model or analysis table) (1 file):
  - `evidence/fast-tip-up/trajectory.csv`
- not balance telemetry: CSV header 'time_s,tilt_deg,rate_dps,arm_l,arm_r,target_l,target_r,torque_l,torque_r,phase,committed,w' has no t_ms column (simulation, model or analysis table) (27 files):
  - `evidence/balance-lower/bounded-catch-v9/nominal.csv`
  - `evidence/balance-lower/bounded-catch-v9/rebound-stress.csv`
  - `evidence/balance-lower/continuous-return-v4/baseline-delayed-impact.csv`
  - `evidence/balance-lower/continuous-return-v4/delayed-impact.csv`
  - `evidence/balance-lower/continuous-return-v4/nominal.csv`
  - `evidence/balance-lower/early-handoff-v6/delayed-impact.csv`
  - `evidence/balance-lower/early-handoff-v6/nominal.csv`
  - `evidence/balance-lower/early-handoff-v6/rebound-stress.csv`
  - `evidence/balance-lower/fast-return-v10/nominal.csv`
  - `evidence/balance-lower/fast-return-v10/rebound-stress.csv`
  - `evidence/balance-lower/fast-return-v12/nominal.csv`
  - `evidence/balance-lower/fast-return-v12/trial_rebound_stress.csv`
  - `evidence/balance-lower/fast-return-v12/trial_v3_delayed_impact.csv`
  - `evidence/balance-lower/fast-return-v13/nominal.csv`
  - `evidence/balance-lower/faster-return-v8/delayed-impact.csv`
  - `evidence/balance-lower/faster-return-v8/nominal.csv`
  - `evidence/balance-lower/faster-return-v8/rebound-stress.csv`
  - `evidence/balance-lower/first-impact-v3/baseline-rebound-stress.csv`
  - `evidence/balance-lower/first-impact-v3/nominal.csv`
  - `evidence/balance-lower/first-impact-v3/rebound-stress.csv`
  - `evidence/balance-lower/forward-catch-v2/nominal.csv`
  - `evidence/balance-lower/forward-preparation-v5/delayed-impact.csv`
  - `evidence/balance-lower/forward-preparation-v5/nominal.csv`
  - `evidence/balance-lower/forward-preparation-v5/rebound-stress.csv`
  - `evidence/balance-lower/supported-return-v7/delayed-impact.csv`
  - `evidence/balance-lower/supported-return-v7/nominal.csv`
  - `evidence/balance-lower/supported-return-v7/rebound-stress.csv`
- not balance telemetry: CSV header 'time_s,tilt_deg,rate_dps,arm_l,arm_r,target_l,target_r,torque_l,torque_r,phase,supported,w' has no t_ms column (simulation, model or analysis table) (1 file):
  - `evidence/balance-lower/nominal.csv`
- not balance telemetry: no t_ms column header (serial monitor/status capture without a log dump) (54 files):
  - `evidence/balance-drive-agility/attached.serial`
  - `evidence/balance-drive-agility/postflash.serial`
  - `evidence/balance-drive-agility/preflash.serial`
  - `evidence/balance-drive-agility/reconnected-preflash.serial`
  - `evidence/balance-drive-agility/runaway-status.serial`
  - `evidence/balance-drive-agility/wobble-status.serial`
  - `evidence/balance-drive-damping/attached.serial`
  - `evidence/balance-drive-damping/postflash.serial`
  - `evidence/balance-drive-damping/preflash.serial`
  - `evidence/balance-drive-response/first-trial.serial`
  - `evidence/balance-drive-response/postflash.serial`
  - `evidence/balance-drive-response/preflash.serial`
  - `evidence/balance-handoff-followup/capture-fix-trial.serial`
  - `evidence/balance-handoff-followup/final-preflash.serial`
  - `evidence/balance-handoff-followup/postflash.serial`
  - `evidence/balance-handoff-followup/posttrial.serial`
  - `evidence/balance-handoff-followup/stationary-preflash.serial`
  - `evidence/balance-recoil-release/first-trial.serial`
  - `evidence/balance-recoil-release/postflash.serial`
  - `evidence/balance-recoil-release/posttrial.serial`
  - `evidence/balance-recoil-release/preflash.serial`
  - `evidence/balance-repeat-2026-09-19/disarmed.serial`
  - `evidence/balance-repeat-2026-09-19/pending-save.serial`
  - `evidence/balance-repeat-2026-09-19/save-observer.serial`
  - `evidence/balance-slow-start/final-status.serial`
  - `evidence/balance-slow-start/initial-observation.serial`
  - `evidence/balance-slow-start/postflash.serial`
  - `evidence/balance-slow-start/preflash.serial`
  - `evidence/balance-slow-start/status-before.serial`
  - `evidence/balance-slow-start/user-test-followup.serial`
  - `evidence/balance-standing-drive/first-trial.serial`
  - `evidence/balance-standing-drive/postflash.serial`
  - `evidence/balance-standing-drive/posttrial.serial`
  - `evidence/balance-standing-drive/preflash.serial`
  - `evidence/balance-standup-fix/first-attempt.serial`
  - `evidence/balance-standup-fix/initial-status.serial`
  - `evidence/balance-standup-fix/postflash.serial`
  - `evidence/balance-standup-fix/preflash.serial`
  - `evidence/balance-standup-fix/reconnected.serial`
  - `evidence/balance-start-diagnosis/after-disarm.serial`
  - `evidence/balance-start-diagnosis/corrected-attempt-ending.serial`
  - `evidence/balance-start-diagnosis/corrected-attempt.serial`
  - `evidence/balance-start-diagnosis/flash-startup.serial`
  - `evidence/balance-start-diagnosis/initial-status.serial`
  - `evidence/balance-start-diagnosis/postflash-status.serial`
  - `evidence/balance-start-diagnosis/preflash-status.serial`
  - `evidence/balance-start-diagnosis/reconnect-register-check.serial`
  - `evidence/balance-start-diagnosis/trigger-observation.serial`
  - `evidence/balance-start-diagnosis/usb-fix-postflash.serial`
  - `evidence/balance-start-diagnosis/usb-fix-preflight.serial`
  - `evidence/balance-startup-recovery/first-success-status.serial`
  - `evidence/balance-startup-recovery/first-trial.serial`
  - `evidence/balance-startup-recovery/postflash.serial`
  - `evidence/balance-startup-recovery/preflash.serial`

## Caveats

- Pre-binary text logs (April-July 2026) map onto canonical columns only where the
  firmware source proves the meaning is identical; other columns are kept as
  `legacy_<name>`. See `hoptools/telemetry/schema.py` (`LEGACY_LAYOUTS`).
- Dates come from filenames (download time); local-time stems have no zone.
- Outcomes are heuristics from the trace and `end_reason`; they never replace the
  operator's report. Operator notes are quoted only where a record names the file.
