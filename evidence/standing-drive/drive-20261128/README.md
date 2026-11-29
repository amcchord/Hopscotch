# Standing drive and signal loss (2026-11-28, night)

Goal (Austin): "drive with confidence while standing", then "drive
aggressively". Carpet, Bluetooth link, no spotter; each trial hops (CH6 fast
stand-up), runs a scripted pattern, then quick-lays down
(`scripts/link_drive_trial.py`), or exercises link loss
(`scripts/link_signal_loss_trial.py`). Per-trial summaries: [trials/](trials/).
Raw runs: `telemetry_logs/bal_20261129T04*_ble_drive_*.bal`. Video:
`output/camera/*` (local, private).

## Drive ladder

Speed loop: wheel acceleration = 8.8·err − 1.5·rate + speed_k·(meas − target)
[+ ki·∫]. "% of target" is the mean measured speed over each segment after
its first 0.5 s.

| Trial | Firmware | Stick (target rad/s) | Back / forward % | Max err (°) | Notes |
| --- | --- | --- | --- | --- | --- |
| drive-s015 | `8dd4ad9` P, k 3 | 0.15 (1.9) | 6 / 32 | 0.96 | P alone holds a speed deficit |
| drive-s030 | `8dd4ad9` P, k 3 | 0.3 (4.4) | 17 / 64 | 1.88 | |
| drivepi-s030 | `1ba63ef` PI | 0.3 (3.4) | 37 / 42 | 3.49 | integral windup: ~30 % overshoot |
| driveband-s030 | `2ba87f6` PI, band 2 | 0.3 (5.1) | t90 — / 1.49 s | 2.73 | back peaked 78 %; stop +24 % |
| driveband-s050 | `2ba87f6` | 0.5 (9.4) | t90 1.85 / 1.8 s | 4.33 | overshoot 4 / 11 %, no saturation |
| drive10-s050 | `42f1318` accel 10 | 0.5 (9.4) | t90 1.3 s back | 3.70 | link stall > 300 ms: hard abort, fell |

All completed trials stayed balanced with zero inner saturation and the quick
laydown completed. A closed-loop model fitted to these runs (0.85 rad/s RMS;
~0.3° lean per rad/s² of wheel acceleration) put a faster pilot ramp ahead of
a lean feedforward on target acceleration: the feedforward cut the rise by
0.1–0.3 s but raised overshoot from ~10 % to 30–50 %.

## Link stall → signal-loss handling

drive10-s050: host→robot frames stopped for > 300 ms (rc_age 85 → 285 ms; the
host's status stream also paused 0.57 s, so the Bluetooth leg stalled, not the
radio). The RC failsafe hard-aborted balance; the robot fell forward from 82°.
Balancing-only stale runs in other trials topped out at 20–120 ms. Austin
chose: on signal loss while standing, stop, hold, then lay down.

| Trial | Firmware | Short stall (0.6 s) | Long loss | Outcome |
| --- | --- | --- | --- | --- |
| sigloss-1 | `9bf5ebc` | kept balancing | laydown requested 0.24 s after the stop | `lower_prepare_disturbed` (rate +15/+16 °/s); fell back |
| sigloss-2 | `5a7be40` | kept balancing | 5 s fallback; down flat | `lower_retract_timeout`: lying at −5.5° failed the absolute 5° flat check |
| sigloss-3 | `9e468e7` | kept balancing, drove again | 5 s fallback (wheel calm never held) | **`lower_complete`**, idle, then disarmed |
| sigloss-4 | `784583e` | kept balancing | settled gate: stop +0.78 s, request +3.04 s | `lower_prepare_disturbed` (rate +33/+43 °/s, tipping back as arms deploy); fell back |

Installed `784583e`: link/GX12 loss while balancing ramps the request to zero
and keeps balancing; after 1 s of loss and 2 s settled (zero request, error
< 2°, rate < 6 °/s; forced after 5 s) it requests the quick laydown, which no
longer aborts on stale operator input. The link revoke (1 s stale/disconnect)
waits until balance is idle; release, disarm and radio override do not.
"Flat" is judged against the floor-home reading.

**Open:** a fault before the laydown commits (prepare/reach) still hard-aborts
an upright, balancing robot (2 of 4 signal-loss laydowns here; 0 of 2 operator
laydowns after driving). Next: cancel instead — return the arms to Forward at
a bounded speed, keep balancing, retry after settling (the reserved
`LowerPhase::Canceling`).
