#!/usr/bin/env python3
"""One supervised-by-camera stand-up over the Bluetooth link.

take control -> arm both -> normal-speed stand-up (CH6 low, one CH11 tap) ->
hold hands-off for --hold seconds (sticks centred) -> supported lowering ->
disarm -> wait for the saved run -> download .bal into the camera directory.

usage: scripts/link_standup_trial.py LABEL [--hold 20] [--fast] [--no-lower] [--port P]
                                      [--min-volts 22.0]

Battery: refuses to start at or below --min-volts (Austin: stop testing at
22 V, raised from 23 V on 2026-11-28) and reports the resting voltage after the run.

Never disarms a robot that is propped on its arms (an aborted lowering left
it at ~58 deg; disarming then dropped it flat and left the arms 0.2 rad off
the floor). It first walks the arms back to the Forward reference recorded
while balancing (CH4 nudge, slow ramp), lowering the body under control.
"""
from __future__ import annotations

import argparse
import json
import math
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
DEADBAND_NORM = 50.0 / 819.0          # firmware default deadband (normalised)
NUDGE_FULL_RAD = 2.0 * math.pi        # ARM_NUDGE_MAX_RAD


def nudge_axis_for(rad: float) -> float:
    """Raw CH4 axis value whose post-deadband nudge equals `rad` (left +, right -)."""
    if rad == 0:
        return 0.0
    return math.copysign(DEADBAND_NORM + abs(rad) / NUDGE_FULL_RAD * (1.0 - DEADBAND_NORM), rad)


def arm_positions(st: P.Status) -> tuple[float, float]:
    m = {x["role"]: x for x in st.to_dict()["motors"]}
    return m["arm_left"]["pos"], m["arm_right"]["pos"]


def stand_up(link: RobotLink, tx: VirtualTransmitter, fast: bool, timeout: float) -> P.Status:
    """Like tx.stand_up(), but reports a refused start (never left idle) within 3 s.

    Posture firmware (SD intent) always hops; a failed attempt lowers SD so the
    robot does not retry on its own during a scored trial.
    """
    tx.require_control()
    if tx.posture:
        tx.set(stand=False)
        tx.wait_frames(3)
        tx.set(stand=True)
    else:
        tx.set(balance_select=True, fast_select=fast)
        tx.wait_frames(3)
        tx.pulse("execute")
    t0, seen = time.monotonic(), False
    while True:
        tx.require_control()
        st = link.status()
        if st.balance_state or st.has(F.BALANCE_ACTIVE):
            seen = True
        elif seen:
            tx.set(stand=False)
            raise LinkError(f"stand-up ended: {st.end_reason or 'unknown reason'}")
        elif time.monotonic() - t0 > 3.0:
            tx.set(stand=False)
            raise LinkError("tip-up refused: robot never left idle (check flat/still, feedback"
                            + (f", posture {st.posture_name})" if tx.posture else ")"))
        if st.balance_state == 2:
            return st
        if time.monotonic() - t0 > timeout:
            raise LinkError(f"timed out waiting for balancing: {st.to_dict()['balance_state_name']}")
        time.sleep(0.05)


def recover_to_floor(link: RobotLink, tx: VirtualTransmitter, forward: tuple[float, float],
                     flat_tilt: float, rate_rad_s: float = 0.15) -> dict:
    """Slowly return both arms to `forward` (absolute) so a propped body comes down.

    Uses the ordinary arm controller (balance idle, arms still armed): CH4 nudge
    is an offset from the arm positions held after the abort, mirrored left +/right -.
    """
    st = link.status()
    left, right = arm_positions(st)
    need = 0.5 * ((forward[0] - left) - (forward[1] - right))
    if abs(need) > 2.5:
        return dict(skipped=f"arm offset {need:+.2f} rad too large for nudge recovery")
    out = dict(start_tilt=round(st.tilt, 2), nudge_rad=round(need, 3))
    tx.set(arm_speed=-1.0, arm_nudge=0.0)
    tx.wait_frames(5)
    steps = max(1, int(abs(need) / rate_rad_s / 0.05))
    for i in range(1, steps + 1):
        tx.set(arm_nudge=nudge_axis_for(need * i / steps))
        time.sleep(0.05)
        if i % 4 == 0:
            st = link.status()
            if abs(st.rate) > 40:          # never chase a fast drop; hold here
                out["held_at_rate"] = round(st.rate, 1)
                break
    time.sleep(1.5)
    st = link.status()
    out["end_tilt"] = round(st.tilt, 2)
    out["flat"] = abs(st.tilt - flat_tilt) < 8.0
    print("recovery:", out, flush=True)
    return out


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
    ap.add_argument("--fast", action="store_true", help="CH6 HIGH at stand-up (fast tip-up)")
    ap.add_argument("--fast-lower", action="store_true", help="also CH6 HIGH at the lowering request")
    ap.add_argument("--no-lower", action="store_true", help="end by disarm (drops) instead of lowering")
    ap.add_argument("--port", default=None)
    ap.add_argument("--min-volts", type=float, default=22.0)
    args = ap.parse_args()

    cam = ProjectCamera()
    result: dict = dict(label=args.label, fast=args.fast, hold_s=args.hold)
    with RobotLink(args.port) as link:
        link.connect()
        st = link.status()
        if st.flags & (F.DRIVE_ARMED | F.ARM_ARMED | F.SAVING_LOG) or st.balance_state:
            print("robot not idle/disarmed:", st.to_dict()["flag_names"], st.to_dict()["balance_state_name"])
            return 2
        result["start_volts"] = round(st.voltage, 2)
        if not st.voltage > args.min_volts:
            print(f"battery {st.voltage:.2f} V <= {args.min_volts} V: stop testing and charge")
            return 3
        flat_tilt = st.tilt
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
            forward = arm_positions(link.status())      # replaced by the homed value once balancing
            rec.note("stand_up requested")
            t0 = time.monotonic()
            try:
                st = stand_up(link, tx, args.fast, 25.0)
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
                st = link.status()
                if st.balance_state == 2 and not fell:
                    # Arms rest at the (floor-homed) Forward by the end of the hold;
                    # 3 s after capture they can still be assisting the landing.
                    forward = arm_positions(st)
                    result["forward_ref"] = [round(v, 3) for v in forward]
                if not fell and not args.no_lower:
                    tx.set(fast_select=args.fast_lower)   # CH6 latches separately per CH11 request
                    tx.wait_frames(3)
                    rec.note("lower requested")
                    try:
                        st = tx.lower(timeout=25.0)
                        print("lowered:", brief(st), flush=True)
                        result["lowered"] = True
                    except LinkError as exc:
                        result["lower_error"] = str(exc)
                        print("lowering problem:", exc, flush=True)
            # Never disarm while the firmware is still lowering the body on its
            # arms (ReturningArms after a tip-up fault, or a lowering in progress).
            try:
                link.wait_status(lambda s: s.balance_state == 0 and not s.has(F.BALANCE_ACTIVE), 20.0,
                                 what="balance idle")
            except Exception as exc:
                print("balance did not return to idle:", exc, flush=True)
            time.sleep(0.5)
            st = link.status()
            # Only a body resting forward on its arms (an aborted lowering) is
            # walked down. A backward fall (tilt past ~85 deg) must never be
            # "recovered": on 2026-11-28 that nudge rolled the robot onto its back.
            lean = st.tilt - flat_tilt
            l_now, r_now = arm_positions(st)
            deployed = 0.5 * ((forward[0] - l_now) - (forward[1] - r_now))   # >0: catch arms out front
            if (st.balance_state == 0 and st.has(F.ARM_ARMED) and abs(st.rate) < 5
                    and (15 < lean < 75 or (15 < lean < 88 and deployed > 1.0))):
                rec.note("recovering arms to floor")
                result["recovery"] = recover_to_floor(link, tx, forward, flat_tilt)
            elif st.balance_state == 0 and lean > 10:
                result["recovery"] = dict(skipped=f"tilt {st.tilt:.1f} deg, rate {st.rate:.1f}: not propped forward")
            st = tx.disarm()
            rec.note("disarmed")
            print("disarmed:", brief(st), flush=True)
            time.sleep(1.5)
        # transmitter released; wait for the run to be saved
        st = link.wait_status(lambda s: not s.has(F.SAVING_LOG) and s.has(F.MAINTENANCE_ALLOWED), 20.0,
                              what="saved run")
        result["end_reason"] = st.end_reason
        result["end_volts"] = round(st.voltage, 2)
        print("end_reason:", st.end_reason, f"battery {st.voltage:.2f} V", flush=True)
        if st.voltage <= args.min_volts + 0.3:
            print(f"battery near the {args.min_volts} V stop: plan to charge", flush=True)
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
