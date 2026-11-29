# Lowering v14: commit margin, rear acceleration setup, floor home (2026-11-28)

Status: installed `8934b1e` (app0, Bluetooth). Root-cause fix verified;
first complete v14 lowering in trial 6.
[Analysis](analyze.py) reproduces [summary.txt](summary.txt) from the archived
captures in `telemetry_logs/`.

## Findings

- **Rear-left acceleration cap.** In 5 of 15 surveyed balance runs the rear-left
  RS05 (ID 30) peaks at 16–26 rad/s² (the RS05 default is 20) while the right
  reaches 31–67, on the same commands — including both 2026-11-28 runs on
  `cebe0ad`. `ACC_RAD=100` is write-only, so setup could never confirm it.
  During lowering preparation the left lag (RMS 1.6–1.8 vs 0.3–0.4 rad/s) let
  the upright controller reach 5.8–6.3 rad/s at commit (September successes:
  2.8–3.8), and `standup2` aborted when the right wheel read 6.08 rad/s one
  tick after commit (`abort_wheel` 6).
- **Fix verified.** Writing `ACC_RAD` after the verified current limit and
  re-asserting it on both rear motors gave symmetric acceleration in both v14
  runs (32/26 and 120/115 rad/s²), symmetric preparation lag (0.44/0.40), a
  3.47 rad/s commit command and a 4.12 rad/s post-commit peak.
- **Operator freshness.** Bluetooth pilot frames exceed the 100 ms freshness in
  ~0.23 % of 10 Hz status samples (2575 samples, max 143 ms). Lowering used it
  as a hard health check: trial 1 caught the body, then ended
  `lower_invalid_feedback` 2.5 s into the descent with fresh motor/IMU data.

## Changes (branch `codex/lower-commit-margin`)

1. Speed setup order: verified current limit → `ACC_RAD` → speed 0; re-assert
   `ACC_RAD` on both rear motors after both are configured.
2. Committed wheel limit: for 200 ms after commit, abort only above 7.5 rad/s or
   after 60 ms above 6; afterwards 6 rad/s is immediate again.
3. Operator lapse up to 200 ms tolerated (`lower_operator_stale` after);
   hardware health immediate. IMU timestamp read before `micros()`.
4. Floor home before every tip-up (0.5 rad/s, 0.45 Nm for 40 ms, Forward
   0.05 rad above contact; waits ≤1 s for fresh feedback after Speed setup).
5. Telemetry schema 14 metadata; pilot flag 8192 = floor homing.

Offline lowering screen (`scripts/simulate_lowering.py --baseline-ref`): 329
cases, no outcome changes. The model's symmetric wheels never reach the
handoff transient, so it shows no regression only.

## Trials (carpet, Bluetooth, no spotter, battery 24.5 → 24.1 V)

| Run (archived `.bal`) | Image | Result |
| --- | --- | --- |
| `…005842Z_ble_v14a_trial1_operator_stale` | `f09facf` | Balanced 15 s; commit and catch passed; `lower_invalid_feedback` mid-descent (operator gap; fixed later). Host then disarmed a propped robot: dropped ~55° to flat, arms 0.2 rad off the floor. |
| (no run) | `34809be` | Tip-up refused: floor home required fresh arm feedback right after the blocking Speed setup (fixed in `8e4e46e`). |
| `…011719Z_ble_v14c_trial3_rollaway` | `8e4e46e` | Floor home: arms moved 0.2 rad down, contact at 0.5 s, Forward within 0.04 rad of the earlier natural rest. Balanced 5.4 s, then startup roll-away (setpoint offset at its +6° clamp, wheels 19 rad/s), backward fall. The host recovery nudge then rolled the robot onto its back (fixed in `4c1d591`). |

| `…012400Z_ble_v14c_trial4_rollaway` | `8e4e46e` | Started with flat tilt −5.8° (pre-crash −3.9°); capture 79.7°; roll-away out of camera view, upside down. |
| `…013248Z_ble_v14d_trial5_prepare_spike` | `37fd407` | Floor home v2 (Forward = resting): capture 85.9°, balanced 18 s; preparation aborted on one +15.1 deg/s rate sample; host recovery lowered it from 52° to flat. |
| `…013737Z_ble_v14e_trial6_lowered` | `8934b1e` | Floor home 0.32 s, stand-up 10.2 s, balanced 19.8 s (RMS 0.14°), commit 3.14 rad/s, peak 3.81, **`lower_complete`**. |

Floor home v1 (Forward 0.05 rad above the detected push) left the lever arm
0.02–0.03 rad short and captures 1–3° low; v2 eases each arm off to resting
(≤0.12 Nm) and reproduced the natural reference within 0.03 rad.

The roll-away matches the September `standup_rollaway` mechanism
([investigation](../../balance-recovery/rollaway-20260921/README.md)); the
floor reference changed balance targets by ~0.1° and is not implicated.
Camera recordings: `output/camera/20261129T0058*`, `…T0117*` (local, private).
