# Hopscotch Telemetry Format (HTF) v1

One format and one decoder for every balance run, past and future. Raw
captures stay byte-for-byte in `telemetry_logs/` and `evidence/`; the
standard library-only package `hoptools.telemetry` decodes them into **run
bundles**. The committed dataset in [`telemetry/`](../telemetry/README.md) is
generated from the raw captures with `python -m hoptools.telemetry build-dataset`.

Goals: robust balance, arm motion while balancing and jumping while balancing
will be tuned with LLM agents in the loop. Every run must therefore be easy to
find (catalog), small enough to read whole (digest), complete (full-rate
samples) and honest about what is known (provenance, units, heuristic outcome
with its basis).

## Sources the decoder accepts

| Source | Produced by | Integrity checks |
| --- | --- | --- |
| `.bal` raw binary (`/bal_log.bin`, magic `BAL2`) | `flushLogToFile`; future `GET /api/log.bin` and Bluetooth download | magic, `header_size`, schema/`sample_size`, exact length, FNV-1a sample checksum |
| `.wire` / `.serial` verbatim CSV transfer | `dumpLog` over Wi-Fi / USB | dump wrapper complete, `# transport_fnv1a` over the raw bytes, `sample_count`, `checksum_valid` |
| `.csv` cleaned export | `scripts/validate_telemetry.py` (via `robot_wifi.py` / `save_telemetry.sh`) | `sample_count`, `checksum_valid`; transport checksum not verifiable (newlines removed) |
| historical `.csv` (April-July 2026) | pre-binary firmware text logs | exact known header layout, row field counts |
| live 240-byte `BalanceSample` records | future Bluetooth 50 Hz stream | `decode_sample(buf, schema, features)` |

### BAL2 binary layout (little-endian, verified against the compiler)

`BalanceLogFileHeader` is 388 bytes on the ESP32-S3 and on host clang
(`tests/test_telemetry_format.py` compiles the firmware headers and compares
every offset below):

| Offset | Field | Type | Meaning |
| ---: | --- | --- | --- |
| 0 | `magic` | uint32 | `0x324C4142` (`"BAL2"`) |
| 4 | `schema_version` | uint16 | 2-14 (current 14) |
| 6 | `header_size` | uint16 | 388 |
| 8 | `sample_size` | uint16 | 220 (schema 2), 236 (schema 3), 240 (schema 4-14) |
| 10 | `reserved` | uint16 | feature bits, exported as `telemetry_features` |
| 12 | `sample_count` | uint32 | records that follow (firmware maximum 6000) |
| 16 / 20 | `start_uptime_ms` / `end_uptime_ms` | uint32 | robot uptime at log start/stop |
| 24 | `checksum` | uint32 | FNV-1a 32 (offset 2166136261, prime 16777619) over the sample bytes only |
| 28 | `build_date` | char[12] | firmware `__DATE__` |
| 40 | `build_time` | char[9] | firmware `__TIME__` |
| 49 | `test_note` | char[64] | operator test note (`none` when empty) |
| 113 | `end_reason` | char[48] | why logging stopped (`unknown` when empty) |
| 161 | padding | 3 bytes | |
| 164 | `config` | `BalanceLogConfigSnapshot`, 224 bytes | controller configuration at log start |

The config snapshot is 39 float32 gains/limits (offsets 0-152), then
`capture_settle_ms`, `arm_hold_max_ms`, `log_duration_ms` (uint32 at 156/160/164),
`balance_loop_hz`, `control_loop_hz` (uint16 at 168/170), `curve_len` (uint8 at
172), `reserved[3]` (173; with feature bit 4: startup-recovery speed x0.1,
force speed x0.1, confirm ms /10) and `curve_frac[6]`, `curve_sp[6]` (176/200).
`schema.CONFIG_SPEC` lists every member in order with its export precision.

Samples follow the header. Schema 2 records are the first 220 bytes of today's
`BalanceSample`, schema 3 the first 236; schemas 4-14 share the 240-byte layout
and differ only in policy metadata and flag meanings. Feature bits
(`schema.FEATURE_BITS`) decide which fields are known: bit 0 `imu_age_ms`,
bit 6 (and schema >= 3) the four pilot fields, bit 8 (and schema >= 4)
`pilot_arm`. Unknown fields are empty in CSV and `None` in Python, never 0.

### Device CSV export

`dumpLog` prints `[Balance] --- Log dump (N bytes, M samples) ---`, then
`# key=value` metadata (feature policy lines, header fields, config), the
column header, one row per sample, `# transport_fnv1a=0x...` and
`[Balance] --- End of log ---`. USB captures may be preceded by loop-profile
lines (`# profile_scope=...`, `# prof_*`, `# stall_*`) from `main.cpp`. The
transport checksum covers the exact bytes from `# === BALANCE CONFIG ===` up to
the trailer line, including the mixed CRLF/LF newlines, which is why `.wire`
and `.serial` files must never be re-saved. The decoder verifies it whenever
the trailer follows the rows (raw order) and raises on mismatch; in a cleaned
`.csv` the trailer precedes the rows, so it records
`not_verifiable_cleaned_export` and dataset provenance points to the matching
raw capture.

## Run bundle

```text
<run_id>/
  run.json      metadata, config, summary, events, outcome, provenance
  digest.csv    ~10 Hz, 18 columns, whole run fits in a prompt
  samples.csv   full rate, canonical columns (optional; regenerated, not committed)
```

### `run_id`

Derived from the primary source filename, keeping its label:
`bal_20260921T030552Z_slow_comparison_wifi` -> `2026-09-21T030552Z_slow_comparison`
(UTC stems keep `Z`), `bal_20260409_220324` -> `2026-04-09T220324` (local time,
zone not recorded), `bal_20260919_wifi_v4_slow_stop` -> `2026-09-19_wifi_v4_slow_stop`,
undated stems -> `undated_<stem>`. A trailing `_wifi` transport tag is dropped
(the transport stays in provenance); `source_stem` keeps the original stem.
Filename timestamps are download times, so `date_basis` says so.

### `run.json` (`"format": "htf-1"`)

| Key | Content |
| --- | --- |
| `run_id`, `source_stem`, `date`, `date_basis` | identity; see above |
| `note` | firmware `test_note` (null when `none`) |
| `operator_notes` | quotes from repository records that name the file or its SHA-256: `{kind, relation, source, line, quote}`. `relation` is `describes` (TUNING_HISTORY table row or run paragraph, evidence README title whose top section names the file or links its `archive.json`, single-file dated session section) or `mentions` (passing reference). Never paraphrased |
| `outcome` | `{label, confidence, outcome_basis[], heuristic: true, detail?, phase?}`; see below |
| `end_reason`, `duration_s`, `recorded_duration_s`, `samples`, `sample_rate_hz`, `start`, `end` | timing; `recorded_duration_s` is the header uptime span when known |
| `firmware` | `telemetry_schema`, `telemetry_features`, `features_decoded`, `sample_size_bytes`, `build_date`, `build_time`, `device_checksum`, `checksum_valid`, `legacy_layout_firmware` (historical layouts: commit that wrote that header) |
| `summary` | `time_in_state`, `reached_balancing`, `first_balancing_at_s`, `balancing_s`; `tilt` (roll range, max roll rate, balancing angle-error max/mean/RMS/percent within 2 deg, setpoint range); `wheels` (max command, max measured speed, max torque, drift range); `arms` (ranges, max tracking error, speed, torque); `power` (min/max bus voltage, max current); `saturation`; `timing` (median/max sample gap, inner-loop, update, feedback and IMU ages); `diag_flag_samples`, `flag_samples`; `lowering` (phases reached, final phase, fast); `markers_pressed`. Only recorded columns are summarized |
| `events` | chronological, each with `t_ms`, `t_s`, `type`: `log_start`, `state`, `flag_first_set`, `diag_first_set`, `pilot_first_set`, `lower_phase`, `marker`, `tilt_excursion` (Balancing, enter 10 deg / exit 5 deg, peak and span, at most 20), `sample_gap` (>= 100 ms, 10 largest), `log_end` (with `end_reason`) |
| `config` | typed controller configuration from the metadata (`sp_curve` as `[frac, sp]` pairs) |
| `profile` | typed USB loop-profile lines when present |
| `metadata` | every `# key=value` line verbatim, in source order (lossless); for `.bal` sources, the header and config lines `dumpLog` would print |
| `columns` | `present` (name -> unit), `absent` (samples.csv columns this source lacks), `legacy` (descriptions) |
| `source_columns`, `column_map` | header exactly as recorded; renamed columns (historical -> `legacy_*`) |
| `digest` | digest file, period, column units and selection rule |
| `provenance` | `source_format` (`bal2`, `device_export_raw`, `device_export_clean`, `legacy_text_log`), `layout` (`device_export`, `bal2_schemaN` or a historical id), `sources[]` (path, sha256, bytes, format, transport, role primary/duplicate, transport-checksum status, `metadata_differs` for re-exports), `checks`, `decoder`, `samples_csv_sha256` (SHA-256 of the exact `samples.csv` the decoder writes), `dedupe_sha256`, `dump_wrapper` |
| `warnings` | non-fatal decoding notes |

JSON is written with insertion-ordered keys, one-space indentation, UTF-8 and
`null` for NaN/inf. Summary numbers are rounded (3 decimals; voltages 2).

### `samples.csv`

Header = the 68 current firmware export names (`schema.CSV_COLUMNS`, the
`dumpLog` order), followed by any `legacy_<name>` columns of a historical
layout. Every run has the same 68 leading columns, so files concatenate and
existing scripts that read export names keep working. Unknown cells are empty.
Integers are decimal; floats are the shortest text that round-trips (float32
aware for binary sources, so `.bal` values are exact). LF line endings.

### `digest.csv`

`t_s, state_name, roll, roll_rate, setpoint, angle_err, motor_vel,
wheel_vel_mean, meas_drift, arm_l, arm_r, arm_l_tgt, arm_r_tgt,
wheel_torque_mean, arm_l_torque, arm_r_torque, lower_phase, marker`.
Rows are the first sample of each 100 ms bucket plus every sample where the
state, lowering phase or marker changes, plus the last sample. Values are
rounded for reading (angles 0.01 deg, arm positions 0.001 rad).
`wheel_*_mean` average the rear-left and rear-right measurements;
`lower_phase` is named only when the run's features include lowering.

### Outcome heuristic

The outcome is computed from the trace and `end_reason` only. It never
claims operator-confirmed success; operator statements live in
`operator_notes` with their source.

| Label | Rule | Confidence |
| --- | --- | --- |
| `lowering_complete` / `lowering_aborted` | `end_reason` `lower_complete` / any other `lower_*` | high |
| `never_balanced` | state never reached Balancing | high with an end reason, else medium |
| `fell` | safety exit (`bailout_angle_error`, `sustained_*`, `tilt out of range (fallen)`, `extreme rate`; `phase` says whether `ramp_complete` was seen), or the last Balancing sample has abs(angle_err) >= 20 deg | high when reason and trace agree; medium otherwise |
| `balancing_at_log_limit` | `duration_limit`/`buffer_full`, or a historical log whose row count equals a former capacity (1500/3000) | high / medium |
| `stopped_while_balanced` | operator stop (`drive disarmed`, `arms disarmed`, `balance_switch_off`, serial/web disarm) with final abs(angle_err) < 20 deg, or a historical log ending below 10 deg | high (medium if 10-20 deg) / low |
| `ended_with_tilt_error` | historical log ending with abs(angle_err) of 10-20 deg (fall and stop indistinguishable) | low |
| `ended_other` | any other end reason (CAN, RC link, timeouts) without a fall signature | medium |

The firmware stops logging when a run ends, so the last TippingUp, Balancing
or Lowering sample is the end of the run in every era.

## Canonical fields

`python -m hoptools.telemetry fields` prints this dictionary as JSON
(`schema.field_dictionary()`). States: 0 Idle, 1 TippingUp, 2 Balancing,
3 ReturningArms, 4 Lowering. Lowering phase = `(pilot_flags >> 8) & 15`;
names come from the run's own `# lowering_phases=` line (v5+:
0 idle, 1 stopping, 2 forward_preparing, 3 descending, 4 ground_hold,
5 retracting, 6 reserved, 7 complete, 8 fault, 9 committing, 10 catching).
`flags`, `diag_flags`, `pilot_flags` and `arm_stage` decoders are
`decode_flags`, `decode_diag_flags`, `decode_pilot_flags` and `ARM_STAGES`.


| # | column | type | unit | offset | export fmt | meaning |
| ---: | --- | --- | --- | ---: | --- | --- |
| 0 | `t_ms` | uint32 | ms | 0 | `%lu` | Milliseconds since this telemetry log started. Also in historical CSV layouts (see below). |
| 1 | `sample_dt_ms` | uint16 | ms | 4 | `%u` | Time since the previous logged sample (0 on the first; saturates at 65535). |
| 2 | `inner_dt_max_us` | uint16 | us | 6 | `%u` | Longest interval between 200 Hz inner balance-loop ticks in this sample window. |
| 3 | `inner_ticks` | uint8 | count | 21 | `%u` | Number of 200 Hz inner-loop ticks in this sample window (nominally 4). |
| 4 | `inner_sat_ticks` | uint8 | count | 22 | `%u` | Inner-loop ticks in this window whose wheel command hit the speed clamp. |
| 5 | `state` | uint8 | enum | 18 | `%u` | Balance state machine state (see BALANCE_STATES). Enum values 0-3 are unchanged since April 2026; 4 (Lowering) was appended in September. Also in historical CSV layouts (see below). |
| 6 | `flags` | uint8 | bitfield | 19 | `%u` | Controller status bits (see FLAG_BITS). July 2026 firmware set only bits 0x02-0x40 with today's meaning. April layouts used different bit meanings and are kept as legacy_flags. Also in historical CSV layouts (see below). |
| 7 | `diag_flags` | uint16 | bitfield | 16 | `%u` | Inner/outer-loop diagnostic bits (see DIAG_BITS). |
| 8 | `marker` | uint16 | count | 14 | `%u` | Operator event-marker counter; increments each time a marker is pressed during logging. |
| 9 | `roll` | float32 | deg | 24 | `%.3f` | Filtered body tilt about the wheel axle (complementary filter); about 82-88 deg when balancing, near 0 lying on the ground. Legacy layouts printed 2 decimals. Also in historical CSV layouts (see below). |
| 10 | `roll_rate` | float32 | deg/s | 28 | `%.3f` | Body tilt rate used by the controller (filtered gyro; a fast-tau rate during lowering and fast tip-up). Also in historical CSV layouts (see below). |
| 11 | `accel_angle` | float32 | deg | 32 | `%.3f` | Accelerometer-only tilt atan2(ay, az). |
| 12 | `gyro_raw` | float32 | deg/s | 36 | `%.3f` | Unfiltered gyro x-axis rate. |
| 13 | `accel_norm` | float32 | g | 40 | `%.4f` | Accelerometer magnitude (about 1 g at rest). |
| 14 | `setpoint` | float32 | deg | 44 | `%.3f` | Effective balance setpoint tilt; 0 outside the Balancing state. Outside Balancing, April 2026 layouts (apr08..apr12d) logged the internal _setpoint variable (often 0) instead of a forced 0. Also in historical CSV layouts (see below). |
| 15 | `angle_err` | float32 | deg | 48 | `%.3f` | setpoint minus filtered tilt, as used by the inner PD loop. Same sign convention (setpoint - tilt) in every firmware version. Also in historical CSV layouts (see below). |
| 16 | `base_sp` | float32 | deg | 52 | `%.3f` | Scheduled base setpoint after slew limiting. |
| 17 | `raw_base_sp` | float32 | deg | 56 | `%.3f` | Scheduled base setpoint before slew limiting (arm-pose curve). |
| 18 | `capture_shift` | float32 | deg | 60 | `%.3f` | Setpoint shift applied at capture (tip-up to balance handoff). |
| 19 | `run_curve_shift` | float32 | deg | 64 | `%.3f` | Per-run setpoint-curve shift. |
| 20 | `motor_vel_raw` | float32 | rad/s | 68 | `%.3f` | Inner-loop rear-wheel velocity command before the speed clamp. |
| 21 | `motor_vel` | float32 | rad/s | 72 | `%.3f` | Rear-wheel common-mode velocity command after the speed clamp. Before July 2026 (CSP era) the same clamped PD velocity was integrated into position targets instead of being sent as a speed command. Also in historical CSV layouts (see below). |
| 22 | `cmd_left` | float32 | rad/s | 76 | `%.3f` | Rear-left wheel speed command after yaw mixing. |
| 23 | `cmd_right` | float32 | rad/s | 80 | `%.3f` | Rear-right wheel speed command after yaw mixing. |
| 24 | `sp_offset` | float32 | deg | 84 | `%.4f` | Rate-limited setpoint offset from the velocity/position outer loop. Also in historical CSV layouts (see below). |
| 25 | `sp_offset_target` | float32 | deg | 88 | `%.4f` | Outer-loop setpoint-offset target before rate limiting. |
| 26 | `target_vel` | float32 | rad/s | 92 | `%.4f` | Outer-loop target wheel velocity (pilot request or drift correction). Also in historical CSV layouts (see below). |
| 27 | `filtered_vel` | float32 | rad/s | 96 | `%.4f` | Filtered measured rear-wheel velocity. |
| 28 | `vel_err` | float32 | rad/s | 100 | `%.4f` | filtered_vel minus target_vel. |
| 29 | `vel_integral` | float32 | deg | 104 | `%.4f` | Integral term of the velocity outer loop (setpoint offset). |
| 30 | `vel_p_term` | float32 | deg | 108 | `%.4f` | Proportional term of the velocity outer loop. |
| 31 | `pos_gate` | float32 | fraction | 112 | `%.4f` | Outer-loop authority gate from tilt error (1 = full authority). The 2026-04-11 legacy pos_gate column is kept as legacy_pos_gate (its firmware source is not in Git). |
| 32 | `shed` | float32 | fraction | 116 | `%.4f` | High-speed shed factor for outer-loop P authority (1 = full). |
| 33 | `bl_pos` | float32 | rad | 120 | `%.3f` | Rear-left wheel motor position feedback. Also in historical CSV layouts (see below). |
| 34 | `br_pos` | float32 | rad | 124 | `%.3f` | Rear-right wheel motor position feedback. Also in historical CSV layouts (see below). |
| 35 | `bl_vel` | float32 | rad/s | 128 | `%.3f` | Rear-left wheel measured velocity. Also in historical CSV layouts (see below). |
| 36 | `br_vel` | float32 | rad/s | 132 | `%.3f` | Rear-right wheel measured velocity. Also in historical CSV layouts (see below). |
| 37 | `bl_torque` | float32 | Nm | 136 | `%.3f` | Rear-left wheel measured torque. |
| 38 | `br_torque` | float32 | Nm | 140 | `%.3f` | Rear-right wheel measured torque. |
| 39 | `feedback_age_l_ms` | uint16 | ms | 8 | `%u` | Age of the newest rear-left wheel feedback frame when sampled. |
| 40 | `feedback_age_r_ms` | uint16 | ms | 10 | `%u` | Age of the newest rear-right wheel feedback frame when sampled. |
| 41 | `arm_l` | float32 | rad | 144 | `%.3f` | Left arm motor position feedback. Also in historical CSV layouts (see below). |
| 42 | `arm_r` | float32 | rad | 148 | `%.3f` | Right arm motor position feedback. Also in historical CSV layouts (see below). |
| 43 | `arm_l_tgt` | float32 | rad | 152 | `%.3f` | Left arm position target. Also in historical CSV layouts (see below). |
| 44 | `arm_r_tgt` | float32 | rad | 156 | `%.3f` | Right arm position target. Also in historical CSV layouts (see below). |
| 45 | `arm_l_vel` | float32 | rad/s | 160 | `%.3f` | Left arm measured velocity. |
| 46 | `arm_r_vel` | float32 | rad/s | 164 | `%.3f` | Right arm measured velocity. |
| 47 | `arm_l_torque` | float32 | Nm | 168 | `%.3f` | Left arm measured torque. |
| 48 | `arm_r_torque` | float32 | Nm | 172 | `%.3f` | Right arm measured torque. |
| 49 | `arm_tip_frac` | float32 | fraction | 184 | `%.4f` | Measured arm pose projected on the calibrated tip axis. |
| 50 | `arm_assist_frac` | float32 | fraction | 188 | `%.4f` | Arm-assist command as a center-axis fraction. |
| 51 | `arm_assist_vel` | float32 | rad/s | 192 | `%.4f` | Filtered velocity error driving arm assist. |
| 52 | `arm_demand` | float32 | fraction | 196 | `%.4f` | Arm-assist demand (center fraction) before the engagement state machine. |
| 53 | `arm_calm_ms` | float32 | ms | 200 | `%.1f` | Accumulated calm time used to re-arm arm assist. |
| 54 | `arm_stage` | uint8 | enum | 20 | `%u` | Arm-assist engagement stage (see ARM_STAGES). |
| 55 | `meas_drift` | float32 | rad | 176 | `%.3f` | Mean rear-wheel position minus its value at balance engage (odometry drift). Also in historical CSV layouts (see below). |
| 56 | `meas_vel` | float32 | rad/s | 180 | `%.3f` | Mean rear-wheel measured velocity (updated while Balancing). Also in historical CSV layouts (see below). |
| 57 | `yaw_diff` | float32 | rad | 204 | `%.3f` | Rear-wheel position difference relative to the heading lock. |
| 58 | `yaw_corr` | float32 | rad/s | 208 | `%.3f` | Yaw-sync correction mixed into the wheel commands. |
| 59 | `update_age_ms` | uint16 | ms | 12 | `%u` | Age of the latest 50 Hz control update seen by the inner loop (deadman input). |
| 60 | `bus_voltage` | float32 | V | 212 | `%.2f` | Motor bus voltage. |
| 61 | `total_current` | float32 | A | 216 | `%.2f` | Total motor current. |
| 62 | `imu_age_ms` | uint8 | ms | 23 | `%u` | Maximum IMU sample age in this window, saturated at 255. Empty when feature bit 0 is absent (unknown, not zero). |
| 63 | `pilot_forward` | float32 | stick | 220 | `%.4f` | Pilot forward/back stick (CH2), normalized -1..1 after deadband. Provided by: BAL2 schema 3-14 when telemetry_features bit 6. |
| 64 | `pilot_steering` | float32 | stick | 224 | `%.4f` | Pilot steering stick (CH1), normalized -1..1 after deadband. Provided by: BAL2 schema 3-14 when telemetry_features bit 6. |
| 65 | `pilot_turn` | float32 | rad/s | 228 | `%.4f` | Shaped pilot turn-rate command (wheel differential). Provided by: BAL2 schema 3-14 when telemetry_features bit 6. |
| 66 | `pilot_flags` | uint32 | bitfield | 232 | `%lu` | Pilot/lowering status bits; lowering phase = (pilot_flags >> 8) & 15 (see decode_pilot_flags). Provided by: BAL2 schema 3-14 when telemetry_features bit 6. |
| 67 | `pilot_arm` | float32 | fraction | 236 | `%.5f` | Planned arm center fraction after recovery priority, before the arm output filter. Provided by: BAL2 schema 4-14 when telemetry_features bit 8. |

## Historical CSV layouts

Before the binary log (2026-07-29) the firmware wrote text CSVs whose headers
changed with the controller. The decoder recognizes each by its exact header
(`schema.LEGACY_LAYOUTS`). A column is mapped onto a canonical name only when
the `logSample()` source of the listed commit computes it the same way as
today (same variable, same units, same sign); everything else is kept as
`legacy_<name>`. The two 2026-04-11 layouts came from uncommitted firmware;
their shared columns are mapped because the committed versions before
(`a869685`) and after (`0acba21`) define them identically. Caveats on mapped
columns: outside Balancing, April layouts logged the internal `_setpoint` (often 0) where today logs a forced 0;
before July `motor_vel` was integrated into position targets (CSP mode)
instead of being a speed command; July `flags` used only bits 0x02-0x40.
The dataset reports which layout each run used (`provenance.layout`).

| layout | firmware | historical header | mapped to canonical | kept as legacy_* |
| --- | --- | --- | --- | --- |
| `apr08` | 0ee53ed (2026-04-08) | 14 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r | integral |
| `apr09a` | 640e491 (2026-04-09) | 18 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r, meas_drift, meas_vel | integral, pos_shift, flags |
| `apr09b` | cc3c8f8..a869685 (2026-04-09..11) | 18 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r, meas_drift, meas_vel | vel_integ, pos_shift, flags |
| `apr11a` | uncommitted (2026-04-11 experiment) | 19 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r, meas_drift, meas_vel | vel_offset, pos_shift, pos_gate, flags |
| `apr11b` | uncommitted (2026-04-11 experiment) | 19 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r, meas_drift, meas_vel | origin_drift, pos_shift, pos_gate, flags |
| `apr12a` | 0acba21 (2026-04-12) | 18 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r, meas_drift, meas_vel | arm_bal_frac, pos_shift, flags |
| `apr12b` | b9395a5 (2026-04-12) | 21 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r, arm_l_tgt, arm_r_tgt, meas_drift, meas_vel | arm_bal_frac, arm_sp_frac, arm_bal_integ, flags |
| `apr12c` | 21f644d (2026-04-12) | 21 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r, arm_l_tgt, arm_r_tgt, meas_drift, meas_vel | arm_bal_frac, vel_trim, arm_bal_integ, flags |
| `apr12d` | 3c4b1bb (2026-04-12) | 20 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r, arm_l_tgt, arm_r_tgt, meas_drift, meas_vel | arm_bal_frac, vel_trim, flags |
| `jul02` | 9f579c8..2ffed40 (2026-07-02..03) | 20 columns | t_ms, state, roll, roll_rate, setpoint, angle_err, motor_vel, sp_offset, target_vel, bl_pos, br_pos, bl_vel, br_vel, arm_l, arm_r, arm_l_tgt, arm_r_tgt, meas_drift, meas_vel, flags |  |

| legacy column | unit | meaning | why not mapped |
| --- | --- | --- | --- |
| `legacy_integral` | deg*s | Cumulative angle-error integral (_cumulative_error). | No canonical equivalent. |
| `legacy_vel_integ` | deg | April velocity integrator output (logged from _setpoint). | Different controller structure from vel_integral; not certainly identical. |
| `legacy_vel_offset` | unknown | Velocity-offset experiment term. | Firmware source not in Git. |
| `legacy_origin_drift` | unknown | Leaky-origin experiment drift term. | Firmware source not in Git. |
| `legacy_pos_shift` | deg | April position-loop setpoint shift (_pos_setpoint_shift). | No canonical equivalent. |
| `legacy_pos_gate` | unknown | Position-loop gate from the 2026-04-11 experiments. | Firmware source not in Git; cannot prove it equals today's pos_gate. |
| `legacy_arm_bal_frac` | fraction | April arm balance-assist fraction. | Predecessor of arm_assist_frac with a different algorithm. |
| `legacy_arm_sp_frac` | fraction | April arm-scheduled setpoint fraction. | No canonical equivalent. |
| `legacy_arm_bal_integ` | unknown | April arm balance-assist integral. | No canonical equivalent. |
| `legacy_vel_trim` | deg | April velocity trim term. | No canonical equivalent. |
| `legacy_flags` | bitfield | April status bits: 0x01 stuck, 0x02/0x04/0x08 safety timers, then (from apr12) 0x10 capture_stable, 0x20 arms_returning, 0x40 ramp_complete, 0x80 arm_correcting. | Bits 0x01 and 0x80 mean something different from today's flags. |

Binary-era CSV exports (schema 1-14) already use canonical names; schema 1 is
the July text log exported by binary-era firmware (`# legacy_file=1`).

## Python API (contract)

Standard library only (Python 3.9+). Import from `hoptools.telemetry`.

```python
# hoptools.telemetry.schema
SAMPLE_SIZE_V4 = 240                     # also SAMPLE_SIZE_V2 = 220, SAMPLE_SIZE_V3 = 236, HEADER_SIZE = 388
SAMPLE_FIELDS: tuple[str, ...]           # BalanceSample members in struct order (schema >= 4)
CSV_COLUMNS: tuple[str, ...]             # canonical column order (= dumpLog export)
FIELDS: dict[str, Field]                 # name, type, unit, description, csv_format, provided_by, aliases, notes
BALANCE_STATES, LOWERING_PHASES, ARM_STAGES, FLAG_BITS, DIAG_BITS, PILOT_FLAG_BITS, FEATURE_BITS
decode_sample(buf: bytes, schema: int = 13, features: int | None = None) -> dict
encode_sample(sample: dict, schema: int = 13) -> bytes
decode_pilot_flags(value, phase_names=None) -> dict   # bools per bit + lower_phase(+_name)
decode_flags(value) -> list[str]; decode_diag_flags(value) -> list[str]; decode_features(value) -> list[str]
lower_phase(pilot_flags) -> int | None; lowering_phase_names(metadata) -> dict[int, str]
present_fields(schema, features) -> tuple[str, ...]; field_dictionary() -> dict

# hoptools.telemetry.balfile
read_bal(data: bytes, *, strict: bool = True, source: str | None = None) -> Run
encode_bal(samples, *, schema_version=13, features=65535, start_uptime_ms=0, end_uptime_ms=None,
           build_date="", build_time="", test_note="", end_reason="", config=None,
           checksum=None, magic=BAL_MAGIC, header_size=388, sample_size=None) -> bytes
iter_samples(data: bytes, schema_version=13, features=None)   # concatenated raw records (live stream)
fnv1a32(data: bytes, value=2166136261) -> int

# hoptools.telemetry.csvlog
read_csv_log(path_or_text, *, source=None, strict=True, transport=None) -> Run

# hoptools.telemetry.model
class TelemetryError(ValueError)
@dataclass class Run: metadata, config, columns, rows, provenance, schema_version, features, header,
                      source_columns, column_map, warnings, float32
    column(name) -> list; has(name) -> bool; records(names=None); samples_csv() -> str
    end_reason; test_note; duration_s; sample_rate_hz; present_columns; legacy_columns

# hoptools.telemetry.bundle
load_file(path, *, display_path=None) -> Run            # .bal/.bin, .csv, .wire, .serial
write_bundle(run, out_dir, *, run_id=None, include_samples=True, document=None) -> Path
bundle_from_file(path, out_dir, *, include_samples=True) -> Path
read_bundle(bundle_dir_or_run_json) -> dict
run_document(run, run_id, ...) -> dict; text_summary(doc) -> str; derive_run_id(stem) -> dict

# hoptools.telemetry.dataset
build_dataset(repo, out_dir=None, *, sources=None, full=False, full_dir=None) -> dict
validate_dataset(repo, dataset_dir=None) -> list[str]   # empty = valid
```

`Run.rows` are dicts of canonical name -> int, float or None. Decoders raise
`TelemetryError` with a specific message on every integrity failure.

Live Bluetooth samples: each 240-byte notification is one schema-14 record (layout shared with 4-13);
call `decode_sample(buf, 13, features)` with the features advertised by the
firmware (or `None` to decode every field). A downloaded `/api/log.bin` is a
complete BAL2 file: `read_bal(data)`, then `write_bundle(run, dir)`.

## Command line

```sh
python -m hoptools.telemetry decode <file>... [-o output/telemetry/decoded] [--no-samples]
python -m hoptools.telemetry summarize <file|bundle>...       # compact text for prompts
python -m hoptools.telemetry build-dataset [--full]          # regenerate telemetry/
python -m hoptools.telemetry validate-dataset                # fresh rebuild must match byte for byte
python -m hoptools.telemetry fields                          # field dictionary as JSON
```

## Changing the format

- New firmware schema: append `BalanceSample` members only; add them to
  `_SAMPLE_SPEC` and `CSV_COLUMNS` in the same order as `dumpLog`, bump
  `CURRENT_SCHEMA`, extend `sample_size()` and `present_fields()`, describe new
  feature bits in `FEATURE_BITS`. `tests/test_telemetry_format.py` compares the
  layout with the compiler and the column/format list with `dumpLog`.
- New historical layout: add a `LegacyLayout` with the commit that wrote it and
  map only columns whose definition is proven identical.
- A change that alters existing bundle meaning bumps the format to `htf-2`.
  Regenerate the dataset with `build-dataset` and commit the result.
