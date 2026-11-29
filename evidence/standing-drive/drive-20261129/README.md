# Laydown cancel, rebound hold, drive-mode handoff (2026-11-29, morning)

Austin: GX12 branch approved for merge; robot plugged back in, "resume testing";
fresh battery after drive-s075b (25.05 V; 23.23 V before the swap).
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
| `34e5aa9` | laydown v16b (`ee25507`): only an early backward disturbance cancels; cap kept; cancel aborts if it chases the body. **Installed** (app1, `marked_valid`) |

## Signal loss (0.6 s stall, then long loss)

| Trial | Firmware | Short stall | Long loss | Contact / rebound / 2nd-fall peak |
| --- | --- | --- | --- | --- |
| sigloss-5 | `cd00857` | kept balancing | committed; bounced off the arms to 86.4 deg, arms kept returning, fell unsupported | 80.3 deg / +48.6 / **-151 deg/s: `lower_motion_limit`** |
| sigloss-6 | `8c60232` | kept balancing | **`lower_complete`**, disarmed | 80.7 / +37.0 (held 0.32 s) / -110 |
| sigloss-7 | `8c60232` | kept balancing | **`lower_complete`**, disarmed | 80.8 / +20.1 (held 0.12 s) / -109 |
| sigloss-8 | `34e5aa9` | kept balancing | **`lower_complete`**, disarmed (laydown 4.1 s after the loss) | 80.0 / +15.5 / -122 |

All quick laydowns on 2026-11-28 bounced 16-49 deg/s off the first contact and
then fell at -101 to -146 deg/s against the 150 deg/s abort. With the v17 hold:
6/6 complete (3 signal-loss, 3 drive), second falls -98 to -124 deg/s. The
v16b backward cancel has not occurred physically (host tests only).

## Drive ladder

| Trial | Firmware | Stick (target) | Result |
| --- | --- | --- | --- |
| drive-s075 | `8c60232` | 0.75 (14.7 rad/s), back first | back peaked 13.2 rad/s (segment ended mid-ramp); the stop overshot to 18 rad/s and leaned 5.4 deg (> 5 deg pilot pause), `ready` never returned: forward/turn segments not driven. Laydown complete (2nd fall -98 deg/s). |
| drive-s075b | `fe43121` | 0.75, forward first | forward peaked 10.0 rad/s in the 1.5 s segment; the stop leaned 5.3 deg (pause); `ready` returned only after the held "back" input (back not driven); turns driven. **Laydown: v16 cancel ran away** (below). |
| drive-s075c | `34e5aa9` | 0.75, script waits for `ready` | all segments driven (ready within 0.27 s); fwd/back 9.8 / 9.9 rad/s in segment, stop peaks 18.0 / 17.2, max error 5.3 deg, no saturation; laydown complete (-124) |
| drive-s100 | `34e5aa9` | 1.0 (target 15.6 at 1.5 s) | all segments driven, no ready waits; fwd/back 12.9 / 10.3 rad/s in segment, stop peaks **20.3** / 18.0 rad/s (~1.1 m/s), max error 5.5 deg, max command 20 of 30, no saturation; full-stick turns; laydown complete (-119) |

Every stop from 0.75-1.0 accelerates first (body leaning forward when the stick
centers): the wheel speed rises 60-85 % above the segment's last value before
braking, and the lean passes the 5 deg pilot pause, so the sticks re-enable
~1-3.5 s after the stop (settled 1 s + 400 ms calm). 1.5 s segments end mid-ramp
(10 rad/s²); the room allows about 1.3 m of travel each way.

### drive-s075 / s075b: why the sticks stopped responding

The 5 deg pause cleared `ready`. Re-arming needs centered sticks plus 400 ms
of strict calm (|wheel| < 0.3 rad/s), and so did leaving drive mode, but at rest
the acceleration law holds a 0.3-0.7 rad/s wheel limit cycle (in every standing
drive since 2026-11-28), so it never ended. `fe43121` hands back to stationary
PD after 1 s settled (|wheel| < 1, rate < 10, error < 2).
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
