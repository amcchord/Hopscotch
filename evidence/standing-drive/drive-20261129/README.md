# Laydown cancel, rebound hold, drive-mode handoff (2026-11-29, morning)

Austin: GX12 branch approved for merge; robot plugged back in, "resume testing".
Carpet, Bluetooth link, no spotter, robot repositioned mid-carpet by Austin.
Scripts: `scripts/link_signal_loss_trial.py`, `scripts/link_drive_trial.py`.
Per-trial summaries: [trials/](trials/). Raw runs:
`telemetry_logs/bal_20261129T1[45]*_ble_drive_*.bal`. Video: `output/camera/*`
(local, private).

## Firmware installed this session

| Commit | Change |
| --- | --- |
| `cd00857` | GX12 merge (`96b72af`), posture follows the signal-loss ride-through, laydown v16: a fault before commit cancels (arms back at 1 rad/s, keep balancing, 1.5 s cooldown) |
| `8c60232` | laydown v17: while descending, hold the arms whenever the body is lifted > 1.5 deg above the lowest supported tilt (above 45 deg) |
| `fe43121` | standing drive: a stopped reference with the robot settled for 1 s ends drive mode (stationary PD), so `ready` can return |

## Signal loss (0.6 s stall, then long loss)

| Trial | Firmware | Short stall | Long loss | Contact / rebound / 2nd-fall peak |
| --- | --- | --- | --- | --- |
| sigloss-5 | `cd00857` | kept balancing | committed; bounced off the arms to 86.4 deg, arms kept returning, fell unsupported | 80.3 deg / +48.6 / **-151 deg/s: `lower_motion_limit`** |
| sigloss-6 | `8c60232` | kept balancing | **`lower_complete`**, disarmed | 80.7 / +37.0 (held 0.32 s) / -110 |
| sigloss-7 | `8c60232` | kept balancing | **`lower_complete`**, disarmed | 80.8 / +20.1 (held 0.12 s) / -109 |

All quick laydowns on 2026-11-28 bounced 16-49 deg/s off the first contact and
then fell at -101 to -146 deg/s against the 150 deg/s abort. No pre-commit
fault occurred today, so the v16 cancel path is covered by host tests only.

## Drive ladder

| Trial | Firmware | Stick (target) | Result |
| --- | --- | --- | --- |
| drive-s075 | `8c60232` | 0.75 (14.7 rad/s), back first | back peaked 13.2 rad/s (segment ended mid-ramp); the stop overshot to 18 rad/s and leaned 5.4 deg (> 5 deg pilot pause), `ready` never returned: forward/turn segments not driven. Laydown complete (2nd fall -98 deg/s). |
| drive-s075b | `fe43121` | 0.75, forward first | forward peaked 10.0 rad/s in the 1.5 s segment; the stop leaned 5.3 deg (pause); `ready` returned only after the held "back" input (back not driven); turns driven. **Laydown: v16 cancel ran away** (below). |

### drive-s075b laydown: the v16 cancel ran the robot forward

The quick laydown reached normally (body departing forward as designed, arms
1.67 rad out, setpoint capped at 85.5 deg). One wheel passed 6 rad/s, a
`lower_prepare_disturbed` fault. Before v16 that aborted and the robot dropped
onto its deployed arms; v16 canceled instead, released the cap (the ordinary
target with arms forward is 91 deg, error 2.6 -> 8.2 deg), and the upright
controller chased the body: wheels to 26 rad/s (command at its 30 limit) for
~1.4 s, about 1.2 m forward, then `bailout_angle_error` falling at -340 deg/s
near the cabinet. v16b (`ee25507`): only a backward disturbance with the arms
less than 1 rad out cancels (sigloss-4's case: +33/+43 deg/s at ~0.5 rad);
forward faults, wheel limits and later reaches abort as before; the cap stays
while canceling; a cancel that sees a wheel over 8 rad/s or error over 6 deg
aborts. Offline model (329 quick cases): v16 canceled 10 faults, v16b 1 (a
stalled reach); outcomes otherwise unchanged.
