#!/usr/bin/env python3
"""Hop, drive a scripted pattern while standing, quick laydown; score each segment.

Builds on link_standup_trial.py (same safety rules, camera + telemetry, saved
run). The pattern is scaled by --stick (CH2/CH1 magnitude, deadband 0.06):

  neutral 1 s, forward, neutral, back (returns near the start), neutral,
  turn right in place, neutral, turn left, neutral

Every segment is scored from the saved run: target vs measured wheel velocity,
max |balance error|, inner command saturation, drift, link-freshness lapses
(pilot flag 8 cleared). The robot is laid down with the quick laydown (CH6
HIGH) and walked back down by the arms if a fault leaves it propped forward.

usage: scripts/link_drive_trial.py LABEL [--stick 0.15] [--seg 1.5] [--normal-laydown]
       [--pattern fwd,back,turn] [--port P] [--min-volts 22.0]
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


def pattern(kinds: list[str], stick: float, seg: float) -> list[tuple[str, float, float, float]]:
    out = [("neutral", 0.0, 0.0, 1.0)]
    # A hard stop can exceed the 5 deg pilot pause: braking (~1.3 s from 15 rad/s),
    # the 1 s settled handoff and the 400 ms ready dwell must fit before new input.
    rest = max(2.5, seg, 1.5 + 2.5 * stick)
    for kind in kinds:
        if kind == "fwd":
            out += [("forward", stick, 0.0, seg), ("neutral", 0.0, 0.0, rest)]
        elif kind == "back":
            out += [("back", -stick, 0.0, seg), ("neutral", 0.0, 0.0, rest)]
        elif kind == "turn":
            out += [("turn_right", 0.0, stick, seg * 0.7), ("neutral", 0.0, 0.0, seg * 0.7),
                    ("turn_left", 0.0, -stick, seg * 0.7), ("neutral", 0.0, 0.0, seg)]
        else:
            raise ValueError(f"unknown pattern element {kind!r}")
    return out


def score(bal: Path, marks: list[dict]) -> dict:
    run = load_file(bal)
    R = run.rows
    out = dict(end_reason=run.end_reason, segments=[])
    bal_rows = [d for d in R if d["state"] == 2]
    if not bal_rows or not marks:
        return out
    t_bal0 = bal_rows[0]["t_ms"]
    # host marks are relative to the first balancing status; map onto t_ms.
    for m in marks:
        lo, hi = t_bal0 + m["t0"] * 1000, t_bal0 + m["t1"] * 1000
        rows = [d for d in R if lo <= d["t_ms"] <= hi and d["state"] == 2]
        if not rows:
            out["segments"].append(dict(name=m["name"], samples=0))
            continue
        tv = [d["target_vel"] for d in rows]
        peak_t = max(tv, key=abs) if tv else 0.0
        reach = next((d["t_ms"] for d in rows if abs(peak_t) > .5 and d["meas_vel"] * peak_t > 0
                      and abs(d["meas_vel"]) >= .9 * abs(peak_t)), None)
        tail = [d for d in rows if d["t_ms"] >= hi - 500]
        extra = dict(
            t90_s=round((reach - lo) / 1000, 2) if reach else None,
            overshoot_pct=round((max(abs(d["meas_vel"]) for d in rows) / abs(peak_t) - 1) * 100) if abs(peak_t) > .5 else None,
            tail_meas=round(sum(d["meas_vel"] for d in tail) / len(tail), 2) if tail else None,
            tail_target=round(sum(d["target_vel"] for d in tail) / len(tail), 2) if tail else None)
        out["segments"].append(dict(
            name=m["name"], samples=len(rows), **extra,
            max_target_vel=round(max(abs(d["target_vel"]) for d in rows), 2),
            max_meas_vel=round(max(abs(d["meas_vel"]) for d in rows), 2),
            max_err=round(max(abs(d["angle_err"]) for d in rows), 2),
            max_cmd=round(max(max(abs(d["cmd_left"]), abs(d["cmd_right"])) for d in rows), 2),
            sat_ticks=int(sum(d["inner_sat_ticks"] for d in rows)),
            drift_range=[round(min(d["meas_drift"] for d in rows), 2), round(max(d["meas_drift"] for d in rows), 2)],
            max_yaw_diff=round(max(abs(d["yaw_diff"]) for d in rows), 3),
            lapses=sum(1 for d in rows if not int(d["pilot_flags"]) & 8),
            ready_drops=sum(1 for d in rows if not int(d["pilot_flags"]) & 1),
        ))
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("label")
    ap.add_argument("--stick", type=float, default=0.15)
    ap.add_argument("--seg", type=float, default=1.5, help="seconds per drive segment")
    ap.add_argument("--pattern", default="fwd,back,turn")
    ap.add_argument("--normal-laydown", action="store_true")
    ap.add_argument("--min-volts", type=float, default=22.0)
    ap.add_argument("--port", default=None)
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--ready-wait", type=float, default=6.0, help="max seconds to wait for pilot ready")
    args = ap.parse_args()
    if not 0 < args.stick <= 1:
        print("--stick must be in (0, 1]")
        return 2
    plan = pattern([k.strip() for k in args.pattern.split(",") if k.strip()], args.stick, args.seg)
    result: dict = dict(label=args.label, stick=args.stick, seg=args.seg, plan=plan, marks=[])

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
        link.note(f"ble drive {args.label} s{args.stick}")
        link.stream(status_hz=10, live=True)
        if args.no_camera:
            from contextlib import nullcontext
            cam = nullcontext(None)
        else:
            cam = ProjectCamera().record(label=args.label)
        with cam as rec:
            out_dir = Path(rec.dir) if rec else ROOT / "output" / "drive" / args.label
            out_dir.mkdir(parents=True, exist_ok=True)
            result["dir"] = str(out_dir.relative_to(ROOT)) if out_dir.is_relative_to(ROOT) else str(out_dir)
            pilot = {"flags": 0}

            def on_sample(sample) -> None:          # latest pilot flags (bit 0 = ready)
                try:
                    pilot["flags"] = int(sample.decode().get("pilot_flags", 0))
                except Exception:
                    pass
            link.live.add_callback(on_sample)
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
                    settle = 4.0   # arm return ends ~2.3 s after capture, then 400 ms neutral before input
                    time.sleep(settle)
                    t0 = time.monotonic()
                    for name, thr, steer, secs in plan:
                        st = link.status()
                        if st.balance_state != 2:
                            result["left_balance"] = dict(at=name, end_reason=st.end_reason)
                            break
                        if thr or steer:
                            # A hard stop can pause the pilot (> 5 deg); wait for
                            # "ready" so the segment is actually driven.
                            w0 = time.monotonic()
                            while not pilot["flags"] & 1 and time.monotonic() - w0 < args.ready_wait:
                                time.sleep(0.05)
                            result.setdefault("ready_waits", []).append(
                                dict(before=name, s=round(time.monotonic() - w0, 2), ready=bool(pilot["flags"] & 1)))
                        mark = dict(name=name, t0=round(time.monotonic() - t0 + settle, 2))
                        tx.drive(thr, steer)
                        end = time.monotonic() + secs
                        while time.monotonic() < end:
                            st = link.status()
                            if st.balance_state != 2:
                                break
                            time.sleep(0.1)
                        mark["t1"] = round(time.monotonic() - t0 + settle, 2)
                        result["marks"].append(mark)
                        print(name, json.dumps(mark), flush=True)
                    tx.drive(0.0, 0.0)
                    time.sleep(2.0)
                    st = link.status()
                    if st.balance_state == 2:
                        forward = ST.arm_positions(st)    # arms rest at Forward while balancing
                        tx.set(fast_select=not args.normal_laydown)
                        tx.wait_frames(3)
                        try:
                            tx.lower(timeout=25.0)
                            result["lowered"] = True
                        except LinkError as exc:
                            result["lower_error"] = str(exc)
                except LinkError as exc:
                    result["error"] = str(exc)
                    print("stand-up/drive problem:", exc, flush=True)
                try:
                    link.wait_status(lambda s: s.balance_state == 0 and not s.has(F.BALANCE_ACTIVE), 20.0,
                                     what="balance idle")
                except Exception as exc:
                    print("balance did not return to idle:", exc, flush=True)
                time.sleep(0.5)
                st = link.status()
                lean = st.tilt - flat_tilt
                l_now, r_now = ST.arm_positions(st)
                deployed = 0.5 * ((forward[0] - l_now) - (forward[1] - r_now))
                if (st.balance_state == 0 and st.has(F.ARM_ARMED) and abs(st.rate) < 5
                        and (15 < lean < 75 or (15 < lean < 88 and deployed > 1.0))):
                    result["recovery"] = ST.recover_to_floor(link, tx, forward, flat_tilt)
                tx.disarm()
        st = link.wait_status(lambda s: not s.has(F.SAVING_LOG) and s.has(F.MAINTENANCE_ALLOWED), 20.0,
                              what="saved run")
        result["end_reason"] = st.end_reason
        result["end_volts"] = round(st.voltage, 2)
        try:
            bal = link.download_log(out_dir / "run.bal")
            result["bal"] = str(bal.relative_to(ROOT)) if bal.is_relative_to(ROOT) else str(bal)
            result["score"] = score(bal, result["marks"])
        except Exception as exc:
            result["download_error"] = str(exc)
    (out_dir / "drive.json").write_text(json.dumps(result, indent=1))
    for seg in (result.get("score") or {}).get("segments", []):
        print(json.dumps(seg), flush=True)
    print(json.dumps({k: result.get(k) for k in ("label", "stick", "end_reason", "lowered", "error",
                                                 "left_balance", "end_volts", "dir")}), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
