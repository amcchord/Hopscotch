# Lowering v14: rear acceleration setup, commit settle, floor home

Use exactly as v13 (center CH1/CH2, pulse CH11; CH6 HIGH for fast). Changes:
each tip-up first lowers both arms until they press the floor and takes that
as Forward; rear Speed setup re-asserts the write-only RS05 acceleration; the
first 200 ms after the lowering commit tolerates a decaying wheel overshoot
(7.5 rad/s ceiling, 60 ms above 6); and a pilot-input lapse aborts only after
200 ms (`lower_operator_stale`). Telemetry schema 14; pilot flag 8192 marks
floor homing. [Evidence and trials](../evidence/balance-lower/handoff-v14-20261128/README.md).

A complete v14 lowering has not yet been observed on hardware.
