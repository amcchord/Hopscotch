#!/usr/bin/env python3
"""One supervised-by-camera stand-up over the Bluetooth link.

take control -> arm both -> normal-speed stand-up (CH6 low, one CH11 tap) ->
hold hands-off for --hold seconds (sticks centred) -> supported lowering ->
disarm -> wait for the saved run -> download .bal into the camera directory.

usage: scripts/link_standup_trial.py LABEL [--hold 20] [--fast] [--no-lower] [--port P]
"""
from __future__ import annotations

import argparse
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

F = P.StatusFlag


def brief(st: P.Status) -> str:
    d = st.to_dict()
    m = {x["role"]: x for x in d["motors"]}
    return (f"{d['balance_state_name']:<10} roll {st.tilt:6.2f} rate {st.rate:6.1f} sp {st.setpoint:6.2f} "
            f"rear v {m['back_left']['vel']:+5.2f}/{m['back_right']['vel']:+5.2f} "
            f"arms {m['arm_left']['pos']:.2f}/{m['arm_right']['pos']:.2f} end '{st.end_reason}'")


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("label")
    ap.add_argument("--hold", type=float, default=20.0)
    ap.add_argument("--fast", action="store_true")
    ap.add_argument("--no-lower", action="store_true", help="end by disarm (drops) instead of lowering")
    ap.add_argument("--port", default=None)
    args = ap.parse_args()

    cam = ProjectCamera()
    result: dict = dict(label=args.label, fast=args.fast, hold_s=args.hold)
    with RobotLink(args.port) as link:
        link.connect()
        st = link.status()
        if st.flags & (F.DRIVE_ARMED | F.ARM_ARMED | F.SAVING_LOG) or st.balance_state:
            print("robot not idle/disarmed:", st.to_dict()["flag_names"], st.to_dict()["balance_state_name"])
            return 2
        link.note(f"ble {args.label}")
        link.stream(status_hz=10, live=True)
        with cam.record(label=args.label) as rec, \
                JsonlRecorder(link, rec.dir / "telemetry.jsonl"), VirtualTransmitter(link) as tx:
            result["dir"] = str(rec.dir)
            print("recording", rec.dir, flush=True)
            time.sleep(2.0)                      # video lead-in
            tx.take_control()
            tx.set(arm_speed=-1.0)
            st = tx.arm()
            print("armed:", brief(st), flush=True)
            time.sleep(2.0)
            rec.note("stand_up requested")
            t0 = time.monotonic()
            try:
                st = tx.stand_up(fast=args.fast, timeout=25.0)
                result["stand_up_s"] = round(time.monotonic() - t0, 2)
                print(f"BALANCING after {result['stand_up_s']} s:", brief(st), flush=True)
                rec.note("balancing")
            except LinkError as exc:
                result["stand_up_error"] = str(exc)
                print("stand-up did not reach balancing:", exc, flush=True)
            if link.status().balance_state == 2:
                end = time.monotonic() + args.hold
                fell = False
                while time.monotonic() < end:
                    st = link.status()
                    print(f"{time.monotonic() - t0:6.1f}s", brief(st), flush=True)
                    if st.balance_state != 2:
                        fell = True
                        result["left_balance"] = st.to_dict()["balance_state_name"]
                        result["end_reason"] = st.end_reason
                        break
                    time.sleep(0.5)
                result["held_s"] = round(time.monotonic() - t0 - result.get("stand_up_s", 0), 1)
                if not fell and not args.no_lower:
                    rec.note("lower requested")
                    try:
                        st = tx.lower(timeout=25.0)
                        print("lowered:", brief(st), flush=True)
                        result["lowered"] = True
                    except LinkError as exc:
                        result["lower_error"] = str(exc)
                        print("lowering problem:", exc, flush=True)
            st = tx.disarm()
            rec.note("disarmed")
            print("disarmed:", brief(st), flush=True)
            time.sleep(1.5)
        # transmitter released; wait for the run to be saved
        st = link.wait_status(lambda s: not s.has(F.SAVING_LOG) and s.has(F.MAINTENANCE_ALLOWED), 20.0,
                              what="saved run")
        result["end_reason"] = st.end_reason
        print("end_reason:", st.end_reason, flush=True)
        try:
            path = link.download_log(Path(result["dir"]) / "run.bal")
            result["bal"] = str(path)
            result["samples"] = link.last_transfer.get("sample_count")
            print("saved", path, result["samples"], "samples", flush=True)
        except Exception as exc:  # keep going; the run stays on the robot
            result["download_error"] = str(exc)
            print("download failed (run stays on robot):", exc, flush=True)
    (Path(result["dir"]) / "trial.json").write_text(json.dumps(result, indent=1))
    print(json.dumps(result), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
