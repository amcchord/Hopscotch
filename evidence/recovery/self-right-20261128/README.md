# Arm lever: on its back and back again (2026-11-28)

Austin: "use the arms to gently put the robot on its back", then self-right.
Tool: `scripts/link_self_right.py` (`--to-back` / default self-right); mirrored
CH4 nudge with slow ramps, monitored over Bluetooth at 10 Hz. Recordings and
host telemetry are local and private: `output/camera/20261129T020113Z_to-back-1`,
`output/camera/20261129T020541Z_self-right-1` (`self_right.json`, `telemetry.jsonl`).
No balance run was logged on the robot (balance idle throughout).

| Run | Image | Path | Result |
| --- | --- | --- | --- |
| to-back-1 | `78b5d5a` | flat → nudge "−" (arms toward underside), drive holding; nose rose ~11°/s to 78° at nudge 1.78 rad, vertical at 2.0 | Arms only at −2.0 rad (forward-down) at vertical: fell backward 95 → 172° in 0.3 s, peak 391 °/s. On its back. |
| self-right-1 | `2c99b0b` | on its back (−168°) → nudge "+" (arms toward top), drive free | Controlled lift ~−10 °/s through ±180 to 98° by nudge 2.2; stood on its rear end held by the arms 98 → 78° for ~6 s (0.08 rad/s ramp); then fell forward onto its wheels ~75 → 0° in 0.35 s, peak 337 °/s. Upright, settled −3.7°. |

## Findings

- The lever works in both directions with modest arm torque (≤ 1.3 Nm).
- Both crossings of vertical end in an uncontrolled ~80° drop: with mirrored
  arms all support is on one side of the body. A gentle crossing needs one arm
  on each side (as the tip-up tripod) or a hand-over to balance at vertical.
- The self-right pauses near vertical for seconds, quasi-static on the rear
  end: a natural point to engage balance (stand, then drive or lower).
- **Tilt filter wrap bug** (fixed in `2c99b0b`): the complementary filter
  blended ±180° readings numerically; on its back the estimate swept through
  0 for seconds with zero rate. Balance never operates near ±180°.
