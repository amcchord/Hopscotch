# Hop reliability and quick laydown (2026-11-28)

Goal (Austin): make the fast stand-up ("hop") "super reliable and stable",
then lay down quickly ("once the arms touch the ground we lift them up
pretty quickly ... under 2 seconds"). Carpet, Bluetooth link, no spotter,
CH6 fast tip-up (2.2 s trajectory) after floor home v2, 8 s hands-off hold,
then the supported lowering. Tool: `scripts/link_hop_batch.py` (repeats
`link_standup_trial.py --fast`, scores each saved run, self-rights if needed).
Per-batch results: [batches/](batches/). Representative raw runs:
`telemetry_logs/bal_20261129T*_ble_hop_*.bal`. Video: `output/camera/*` (local, private).

**Hop success** = reached balancing and settled (|err| < 1° and both rear
wheels < 0.5 rad/s for 1 s) with no bailout. Landing = first 3 s of balancing.

| Batch | Firmware | Hops | Landing max err (°) | Max wheel (rad/s) | Drift (rad) | Request→settled (s) | Laydown complete |
| --- | --- | ---: | --- | --- | --- | --- | ---: |
| base22 | `2c99b0b` | 2/2 | 1.87–3.17 | 3.86–6.01 | 2.69–4.62 | 7.44–7.84 | 1/2 |
| flat22 | `607166a` | 5/5 | 0.50–1.44 | 1.52–3.06 | 0.72–2.16 | 5.64–7.23 | 3/5 |
| ease22 | `65313d1` | 5/5 | 1.14–1.69 | 2.34–3.50 | 2.26–3.43 | 6.53–8.06 | 1/5 |
| brake22 | `f5e6d37` | 4/4 | 2.05–2.39 | 4.10–4.79 | 3.39–5.66 | 7.84–9.01 | 1/4 |
| hybrid22 | `e951dbd` | 6/6 | 0.24–0.66 | 1.13–2.20 | 0.08–0.93 | 3.64–6.05 | 1/6 |
| load22 | `63f4f15` | 6/6 | 0.34–0.98 | 1.27–1.76 | 0.31–2.06 | 3.96–6.37 | 5/6 |
| final22 | `63f4f15` | 6/6 | 0.45–0.60 | 1.19–2.05 | 0.15–0.87 | 3.55–5.26 | 3/6 |
| fastlow22 | `8867f1c` | 6/6 | 0.53–1.28 | 1.36–2.79 | 0.69–1.38 | 4.96–6.30 | 1/6 (old fast laydown) |
| quick22 | `b67618d` | 4/4 | 0.47–0.57 | 1.17–1.29 | 0.16–0.24 | 3.85–4.79 | 4/4 (quick, 3.4 s) |
| quickb22 | `270d8a9` | 4/4 | 0.36–0.46 | 0.97–1.21 | 0.09–0.16 | 3.45–3.85 | **4/4 (quick, 2.54–2.60 s)** |

48/48 hops balanced and settled. On the trim rule now installed (`e951dbd`
onward): 32/32, landing error ≤ 0.98° (≤ 0.66° in 26 of them).

## What mattered

1. **Landing reference.** During the post-capture arm return the base setpoint
   runs to the arms-forward equilibrium (84 + trim). The stored trim goes stale
   by ~2° after hard impacts (sensor frame shifts; across 9 runs the settled
   equilibrium equalled the lying-flat reading + 89.99°, sd 0.22). But the flat
   reading also carries floor slope: as the robot crept over the carpet it
   drifted −4.0 → −3.1° while the equilibrium held at 85.5°, and landing error
   tracked that overshoot (flat22 → brake22). **Rule:** stored trim unless the
   flat-based value disagrees by > 1.5° (a sensor shift).
2. **Rejected:** easing out the arm return (worse landings, ease22) — reverted.
3. **Laydown catch.** After a hop the arms are at −1.6 rad and 3.3 rad/s at
   commit and hit the carpet ~80–100 ms later, inside a 100 ms first-load blind
   window, so the impact bounce read as an unsupported rebound (40 ms now);
   single-sample rebounds just over 12 °/s now need 40 ms; the post-catch wheel
   stop is 8 rad/s² (effect not separately verified).
4. **Quick laydown (CH6 HIGH at the lowering request).** The old fast mode
   waited for a confirmed two-arm dwell and bounced off rigid arms (rebounds to
   43 °/s, 1/6 complete). Quick mode yields as soon as both arms bear load (one
   ≥ 0.4 Nm, the other ≥ 0.2 Nm) and returns them at 1.2 rad/s, easing near
   110 °/s, free fall at 140 °/s, abort 150 °/s, taper 15→4°, calm wait 250 ms.
   Offline screen: 2.5 and 1.6 rad/s failed 12 model variants; 1.2 none.
   Robot: request→flat 2.54–2.60 s, contact→flat ~1.6 s, peak 117–128 °/s.

## Open

- Normal-speed (CH6 low) laydown after hops: 50–83 % per batch; quick mode is
  the reliable path so far (8/8 across two firmware steps, n is small).
- Peak descent 117–128 °/s leaves ~10–20 % margin to the 140/150 guards.
- One remaining rebound case: one arm at 0.25–0.33 Nm only (load22-4).
