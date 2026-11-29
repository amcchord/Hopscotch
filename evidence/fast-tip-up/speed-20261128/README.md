# Stand-up speed over Bluetooth (2026-11-28)

Goal (Austin): stand up as fast as stays stable, eventually "hop" upright and
drive away. Carpet, Bluetooth link, floor home v2, normal-speed lowering after
each hold. [breakdown.py](breakdown.py) reproduces [summary.txt](summary.txt)
from the archived `.bal` runs (robot clock from the CH11 request; the host also
waits the 0.5 s single-tap window).

| Run | Trajectory | Balancing at | Settle | First 3 s max err / wheel / drift | Tip peak rate | End |
| --- | --- | ---: | ---: | --- | ---: | --- |
| `…013737Z_ble_v14e_trial6_lowered` | normal (0.7 rad/s ramp) | 9.20 s | 1.1 s | 0.40° / 1.1 rad/s / 0.45 rad | 30 °/s | lowered |
| `…014303Z_ble_fast26_trial1_lowered` | fast 2.6 s, 2.2 rad/s | 3.25 s | 2.3 s | 0.80° / 1.7 / 0.59 | 60 °/s | lowered |
| `…014809Z_ble_fast22_trial1_tip_rc_abort` | fast 2.2 s, 2.6 rad/s | — | — | aborted 1.5 s into the tip (`fast_tip_feedback_or_RC`) | 70 °/s | propped ~35° |
| `…015237Z_ble_fast22_trial2_lowered` | fast 2.2 s, 2.6 rad/s | 3.27 s* | 4.5 s | 1.31° / 3.2 / 1.28 | 72 °/s | lowered |

\* Includes 0.74 s of floor homing (right arm started 0.22 rad off the floor);
the tip itself took 2.06 s versus 2.4 s at 2.6 s.

Findings: the 2.2 s trajectory is stable but lands harder (settle 4.5 s, twice
the wheel speed and drift). The abort came from the strict 100 ms operator
freshness in fast tip-up health, now debounced to 200 ms (`78b5d5a`); tip-up
faults with the body propped now lower it on the arms. Remaining time budget:
0.5 s tap window, 0.3–0.7 s floor home, ~0.4 s fast-start qualification, ~2 s
trajectory, then 2–4 s settle before standing drive is ready. A real "hop"
needs a dynamic stand-up that hands over to balance mid-rotation rather than
a supported tripod capture.
