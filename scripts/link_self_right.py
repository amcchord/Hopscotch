#!/usr/bin/env python3
"""Self-right an upside-down robot with an arm lever, over the Bluetooth link.

Lying on its back the body's top faces the floor. CH4 nudge "+" (left +,
right -) rotates both arms toward the top (it raised the paddles when flat,
2026-11-28 actuator map), so here it presses the paddles into the floor and
lifts the front end: tilt runs back from ~180 toward 90 deg, the reverse of a
backward fall (85 -> 118 -> 134 -> 171 deg on 2026-11-28). Past vertical the
body tips onto its wheels. The arms then return toward their armed position.

Arms only (drive stays disarmed so the wheels can roll on landing), slow arm
speed (CH5 low), nudge ramped at --rate rad/s and slowed near vertical.
Stops: body rate > 90 deg/s (pause), arm stall (> --stall-nm for 0.5 s), body
rolling further over (> 215 deg), nudge limit, battery <= 22 V at start.
Every run records camera video and telemetry like link_standup_trial.py.

--to-back does the reverse on purpose (Austin, 2026-11-28: "use the arms to
gently put the robot on its back"): from flat, nudge "-" presses the paddles
into the floor and lifts the nose; the arms become legs near vertical and let
the body over onto its back. Drive stays armed (rear wheels hold the pivot).
After either maneuver the nudge returns to 0 (the arms' armed body position).

Posture firmware (HelloRsp capability POSTURE) owns this maneuver: the FLIP
macro button runs the same lever on the robot (to-back from flat, self-right
from its back, wheels released while self-righting). This tool then presses
FLIP and records the result; --manual keeps the host-driven nudge lever (the
master switch arms both groups, so the wheels stay armed).

usage: scripts/link_self_right.py LABEL [--to-back] [--rate 0.25] [--max-rad 2.8]
       [--port P] [--force] [--manual]   (--force: emulator only, skip the pose precondition)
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

from hoptools.link import RobotLink, VirtualTransmitter  # noqa: E402
from hoptools.link import protocol as P  # noqa: E402
from hoptools.link.record import JsonlRecorder  # noqa: E402

F = P.StatusFlag
DEADBAND_NORM = 50.0 / 819.0
NUDGE_FULL_RAD = 2.0 * math.pi


def nudge_axis_for(rad: float) -> float:
    if rad == 0:
        return 0.0
    return math.copysign(DEADBAND_NORM + abs(rad) / NUDGE_FULL_RAD * (1.0 - DEADBAND_NORM), rad)


def unwrap(tilt: float) -> float:
    """0 = flat on wheels, ~85 standing, ~180 on its back (either wrap sign)."""
    return tilt + 360.0 if tilt < -90.0 else tilt


def arms(st: P.Status) -> dict:
    m = {x["role"]: x for x in st.to_dict()["motors"]}
    return {k: (m[k]["pos"], m[k]["torque"]) for k in ("arm_left", "arm_right")}


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("label")
    ap.add_argument("--rate", type=float, default=0.25, help="nudge ramp rad/s while lifting")
    ap.add_argument("--near-rate", type=float, default=0.08, help="nudge ramp rad/s near vertical")
    ap.add_argument("--max-rad", type=float, default=2.8)
    ap.add_argument("--stall-nm", type=float, default=3.5)
    ap.add_argument("--min-volts", type=float, default=22.0)
    ap.add_argument("--port", default=None)
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--to-back", action="store_true", help="flat -> on its back instead of self-righting")
    ap.add_argument("--manual", action="store_true", help="posture firmware: host nudge lever instead of the FLIP macro")
    args = ap.parse_args()
    sign = -1.0 if args.to_back else 1.0          # nudge direction
    if args.to_back and args.max_rad == 2.8:
        args.max_rad = 3.8
    if args.force and not (args.port or "").startswith("socket://"):
        print("--force is for the emulator only")
        return 2

    result: dict = dict(label=args.label, mode="to-back" if args.to_back else "self-right",
                        rate=args.rate, max_rad=args.max_rad, events=[])
    log = result["events"]

    def note(text: str, **kw) -> None:
        kw["t"] = round(time.monotonic() - t0, 2)
        kw["what"] = text
        log.append(kw)
        print(json.dumps(kw), flush=True)

    t0 = time.monotonic()
    with RobotLink(args.port) as link:
        link.connect()
        st = link.status()
        u0 = unwrap(st.tilt)
        result.update(start_tilt=round(st.tilt, 2), start_volts=round(st.voltage, 2))
        if st.flags & (F.DRIVE_ARMED | F.ARM_ARMED | F.SAVING_LOG) or st.balance_state:
            print("robot not idle/disarmed")
            return 2
        if not st.voltage > args.min_volts:
            print(f"battery {st.voltage:.2f} V <= {args.min_volts} V: stop testing")
            return 3
        start_ok = (abs(u0) <= 20.0) if args.to_back else (140.0 <= u0 <= 220.0)
        if not args.force and not (start_ok and abs(st.rate) < 5):
            print(f"not in the start pose and still (tilt {st.tilt:.1f}, rate {st.rate:.1f})")
            return 2

        def progress(u: float) -> float:
            """Degrees travelled from the start pose toward the goal pose."""
            return u if args.to_back else 180.0 - u
        link.note(f"ble self-right {args.label}")
        link.stream(status_hz=10, live=False)
        if args.no_camera:
            from contextlib import nullcontext
            cam_ctx = nullcontext(None)
        else:
            from hoptools.camera import ProjectCamera
            cam_ctx = ProjectCamera().record(label=args.label)
        out_dir = None
        with cam_ctx as rec:
            out_dir = Path(rec.dir) if rec else ROOT / "output" / "self-right" / args.label
            out_dir.mkdir(parents=True, exist_ok=True)
            with JsonlRecorder(link, out_dir / "telemetry.jsonl"), VirtualTransmitter(link) as tx:
                time.sleep(1.5)
                tx.take_control()
                tx.set(arm_speed=-1.0, arm_nudge=0.0)
                tx.wait_frames(3)
                tx.arm(drive=args.to_back, arms=True)
                time.sleep(1.5)
                note("arms armed", tilt=round(link.status().tilt, 2))
                if tx.posture and not args.manual:
                    # The robot runs the lever itself (src/posture.h ArmLever). FLIP from
                    # flat goes over onto its back and self-rights again; from its back
                    # it only self-rights.
                    note("FLIP macro", posture=link.status().posture_name)
                    st = tx.macro("flip", timeout=120)
                    result["lift_end"] = "firmware"
                    result["end_tilt"] = round(st.tilt, 2)
                    result["upright"] = abs(unwrap(st.tilt)) < 30
                    result["on_back"] = 140 <= unwrap(st.tilt) <= 220
                    note("flip finished", tilt=round(st.tilt, 2), posture=st.posture_name)
                    tx.disarm()
                    note("disarmed", tilt=round(st.tilt, 2))
                    phase = "firmware"
                else:
                    phase = "lift"
                if phase != "firmware":   # host-driven nudge lever (legacy firmware, or --manual)
                    nudge, stall_s, landed_s = 0.0, 0.0, 0.0
                    period = 0.1
                    while phase in ("lift", "near"):
                        st = link.status()
                        u = unwrap(st.tilt)
                        d = progress(u)
                        a = arms(st)
                        worst = max(abs(a["arm_left"][1]), abs(a["arm_right"][1]))
                        stall_s = stall_s + period if worst > args.stall_nm else 0.0
                        landed_s = landed_s + period if d >= (150 if args.to_back else 135) else 0.0
                        if landed_s >= 0.3:          # one bad reading cannot end the maneuver
                            note("on its back" if args.to_back else "on its wheels",
                                 tilt=round(st.tilt, 2), nudge=round(nudge, 3))
                            phase = "landed"
                            break
                        if d < (-20 if args.to_back else -35):
                            note("moving away from the goal: stop", tilt=round(st.tilt, 2), nudge=round(nudge, 3))
                            phase = "abort"
                            break
                        if stall_s >= 0.5:
                            note("arm stall: stop", torque=round(worst, 2), nudge=round(nudge, 3), tilt=round(st.tilt, 2))
                            phase = "abort"
                            break
                        if nudge >= args.max_rad:
                            note("nudge limit reached", tilt=round(st.tilt, 2))
                            phase = "abort"
                            break
                        if phase == "lift" and d >= 75:
                            phase = "near"
                            note("near vertical", tilt=round(st.tilt, 2), nudge=round(nudge, 3))
                        if abs(st.rate) <= 90:     # pause the ramp while the body is moving fast
                            step = (args.near_rate if phase == "near" else args.rate) * period
                            nudge = min(args.max_rad, nudge + step)
                            tx.set(arm_nudge=nudge_axis_for(sign * nudge))
                        time.sleep(period)
                    result["lift_end"] = phase
                    result["peak_nudge"] = round(nudge, 3)
                    time.sleep(2.0)
                    st = link.status()
                    result["after_lift_tilt"] = round(st.tilt, 2)
                    note("settled", tilt=round(st.tilt, 2), rate=round(st.rate, 1))
                    # Return the arms toward their armed (body-frame) position; stop if
                    # they meet the floor (upright) or the body starts moving again.
                    while nudge > 0:
                        nudge = max(0.0, nudge - 0.4 * period)
                        tx.set(arm_nudge=nudge_axis_for(sign * nudge))
                        time.sleep(period)
                        st = link.status()
                        a = arms(st)
                        push = -a["arm_left"][1] + a["arm_right"][1]   # down = left -, right +
                        if not args.to_back and unwrap(st.tilt) < 45 and push > 1.2:
                            note("arms met the floor on return", nudge=round(nudge, 3))
                            break
                        if abs(st.rate) > 40:
                            note("body moving during return: hold", nudge=round(nudge, 3), rate=round(st.rate, 1))
                            break
                    time.sleep(1.0)
                    st = link.status()
                    result["end_tilt"] = round(st.tilt, 2)
                    result["upright"] = abs(unwrap(st.tilt)) < 30
                    result["on_back"] = 140 <= unwrap(st.tilt) <= 220
                    tx.disarm()
                    note("disarmed", tilt=round(st.tilt, 2))
        st = link.status()
        result["end_volts"] = round(st.voltage, 2)
    (out_dir / "self_right.json").write_text(json.dumps(result, indent=1))
    print(json.dumps({k: v for k, v in result.items() if k != "events"}), flush=True)
    if result.get("lift_end") == "firmware":       # FLIP always ends back on its wheels
        return 0 if result.get("upright") else 1
    return 0 if result.get("on_back" if args.to_back else "upright") else 1


if __name__ == "__main__":
    sys.exit(main())
