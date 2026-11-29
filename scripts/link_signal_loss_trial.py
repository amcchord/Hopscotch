#!/usr/bin/env python3
"""Stand up, then cut the Bluetooth RC frames to exercise signal-loss handling.

Expected firmware behavior (2026-11-28 decision, BALANCE_SIGNAL_LOSS_LOWER_MS):

  short stall  (< 1 s)  keeps balancing; the drive request ramps to zero; after
                        frames return, centered sticks re-enable driving
  long loss    (>= 1 s) keeps balancing stopped, then the quick laydown; once
                        idle the link revoke runs and the robot disarms itself

Frames are paused with VirtualTransmitter.stop(release=False) and resumed with
start(); status telemetry keeps flowing meanwhile. Same safety rules, camera
and saved-run download as link_standup_trial.py.

usage: scripts/link_signal_loss_trial.py LABEL [--short 0.6] [--stick 0.3] [--skip-short]
"""
from __future__ import annotations

import argparse
import importlib.util
import json
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hoptools.camera import ProjectCamera  # noqa: E402
from hoptools.link import RobotLink, VirtualTransmitter  # noqa: E402
from hoptools.link import protocol as P  # noqa: E402
from hoptools.link.errors import LinkError  # noqa: E402
from hoptools.link.record import JsonlRecorder  # noqa: E402
from hoptools.telemetry import load_file  # noqa: E402

_spec = importlib.util.spec_from_file_location("standup_trial", ROOT / "scripts" / "link_standup_trial.py")
ST = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(ST)
F = P.StatusFlag


def watch(link: RobotLink, seconds: float, until=None) -> list[tuple[float, int, bool, bool, float]]:
    """Samples (t, balance_state, drive_armed, arm_armed, tilt) for `seconds` or until `until(st)`."""
    out = []
    t0 = time.monotonic()
    while time.monotonic() - t0 < seconds:
        st = link.status()
        out.append((round(time.monotonic() - t0, 2), st.balance_state, st.has(F.DRIVE_ARMED),
                    st.has(F.ARM_ARMED), round(st.tilt, 1)))
        if until and until(st):
            break
        time.sleep(0.05)
    return out


def transitions(samples) -> list:
    keep, prev = [], None
    for s in samples:
        key = s[1:4]
        if key != prev:
            keep.append(s)
            prev = key
    return keep


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("label")
    ap.add_argument("--short", type=float, default=0.6, help="short stall length (s)")
    ap.add_argument("--stick", type=float, default=0.3, help="forward stick before each stall")
    ap.add_argument("--skip-short", action="store_true")
    ap.add_argument("--min-volts", type=float, default=22.0)
    ap.add_argument("--port", default=None)
    args = ap.parse_args()
    result: dict = dict(label=args.label, short_s=args.short, stick=args.stick)

    with RobotLink(args.port) as link:
        link.connect()
        st = link.status()
        if st.flags & (F.DRIVE_ARMED | F.ARM_ARMED | F.SAVING_LOG) or st.balance_state:
            print("robot not idle/disarmed")
            return 2
        if not st.voltage > args.min_volts:
            print(f"battery {st.voltage:.2f} V <= {args.min_volts} V: stop testing and charge")
            return 3
        flat_tilt = st.tilt
        result["start_volts"] = round(st.voltage, 2)
        link.note(f"ble signal-loss {args.label}")
        link.stream(status_hz=10, live=True)
        with ProjectCamera().record(label=args.label) as rec:
            out_dir = Path(rec.dir)
            result["dir"] = str(out_dir.relative_to(ROOT)) if out_dir.is_relative_to(ROOT) else str(out_dir)
            with JsonlRecorder(link, out_dir / "telemetry.jsonl"), VirtualTransmitter(link) as tx:
                time.sleep(1.5)
                tx.take_control()
                tx.set(arm_speed=-1.0)
                tx.arm()
                time.sleep(1.5)
                forward = ST.arm_positions(link.status())
                try:
                    ST.stand_up(link, tx, True, 25.0)
                    print("balancing", flush=True)
                    time.sleep(4.0)
                    if not args.skip_short:
                        tx.drive(args.stick, 0.0)
                        time.sleep(1.0)
                        tx.stop(release=False)                      # frames stop mid-drive
                        short = watch(link, args.short)
                        tx.drive(0.0, 0.0)
                        tx.start()
                        after = watch(link, 2.0)
                        result["short"] = dict(during=transitions(short), after=transitions(after),
                                               balancing_after=after[-1][1] == 2)
                        print("short stall:", json.dumps(result["short"]), flush=True)
                        if after[-1][1] == 2:                       # drive again: input re-accepted?
                            tx.drive(args.stick, 0.0)
                            time.sleep(1.0)
                            tx.drive(0.0, 0.0)
                            time.sleep(2.5)
                    st = link.status()
                    if st.balance_state == 2:
                        tx.drive(args.stick, 0.0)
                        time.sleep(1.0)
                        t_loss = time.monotonic()
                        tx.stop(release=False)                      # long loss
                        long = watch(link, 15.0, until=lambda s: s.balance_state == 0
                                     and not s.has(F.DRIVE_ARMED) and not s.has(F.ARM_ARMED))
                        result["long"] = dict(timeline=transitions(long),
                                              disarmed=not long[-1][2] and not long[-1][3],
                                              idle=long[-1][1] == 0,
                                              final_lean=round(long[-1][4] - flat_tilt, 1),
                                              seconds=round(time.monotonic() - t_loss, 2))
                        print("long loss:", json.dumps(result["long"]), flush=True)
                    else:
                        result["left_balance"] = st.end_reason
                except LinkError as exc:
                    result["error"] = str(exc)
                    print("problem:", exc, flush=True)
                st = link.status()
                lean = st.tilt - flat_tilt
                if st.balance_state == 0 and st.has(F.ARM_ARMED) and abs(st.rate) < 5 and 15 < lean < 88:
                    tx.start()
                    tx.take_control()
                    result["recovery"] = ST.recover_to_floor(link, tx, forward, flat_tilt)
        st = link.wait_status(lambda s: not s.has(F.SAVING_LOG) and s.has(F.MAINTENANCE_ALLOWED), 20.0,
                              what="saved run")
        result["end_reason"] = st.end_reason
        result["end_volts"] = round(st.voltage, 2)
        try:
            bal = link.download_log(out_dir / "run.bal")
            result["bal"] = str(bal.relative_to(ROOT)) if bal.is_relative_to(ROOT) else str(bal)
            run = load_file(bal)
            result["log_end_reason"] = run.end_reason
            states = [(d["t_ms"], d["state"]) for d in run.rows]
            result["log_states"] = [s for i, s in enumerate(states) if i == 0 or s[1] != states[i - 1][1]]
        except Exception as exc:
            result["download_error"] = str(exc)
    (out_dir / "signal_loss.json").write_text(json.dumps(result, indent=1))
    print(json.dumps({k: result.get(k) for k in ("label", "end_reason", "log_end_reason", "error",
                                                 "left_balance", "end_volts", "dir")}), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
