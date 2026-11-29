#!/usr/bin/env python3
"""Gentle actuator mapping over the Bluetooth link.

Drive group alone: short ~10% throttle/steering pulses (about 1.3 rad/s wheel
request for 0.8 s). Arm group alone: slow arm speed (CH5 low), nudge ramped
over 1.5 s to +/- a small angle, held, ramped back. Every step records motor
position/velocity/torque deltas and full-resolution camera snapshots.

Self-limits: aborts (centre everything, disarm) if tilt changes > MAX_TILT_DEG,
any motor reports an error, a wheel travels > MAX_WHEEL_RAD in one step, or an
arm's torque rises > MAX_ARM_TORQUE above its resting value (ramp reverses).

usage: scripts/link_map_actuators.py OUTDIR [--port P] [--no-camera] [--phase drive|arms|both]
       [--arm-rad 0.15]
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
from hoptools.link.record import JsonlRecorder  # noqa: E402

MAX_TILT_DEG = 6.0
MAX_WHEEL_RAD = 4.0
MAX_ARM_TORQUE = 1.2
DEADBAND_NORM = 50.0 / 819.0          # firmware default deadband, normalised
NUDGE_FULL_RAD = 2.0 * math.pi        # ARM_NUDGE_MAX_RAD


class Abort(RuntimeError):
    pass


def nudge_axis_for(rad: float) -> float:
    """Raw CH4 axis value whose post-deadband nudge equals `rad`."""
    if rad == 0:
        return 0.0
    n = abs(rad) / NUDGE_FULL_RAD
    raw = DEADBAND_NORM + n * (1.0 - DEADBAND_NORM)
    return math.copysign(raw, rad)


def snap_motors(st) -> dict:
    d = st.to_dict()
    return {m["role"]: dict(id=m["id"], pos=m["pos"], vel=m["vel"], torque=m["torque"], error=m["error"],
                            flags=m["flags"]) for m in d["motors"]}


class Mapper:
    def __init__(self, link: RobotLink, tx: VirtualTransmitter, out: Path, camera, log):
        self.link, self.tx, self.out, self.cam, self.log = link, tx, out, camera, log
        self.results: list[dict] = []
        self.tilt0 = None
        self.arm_torque0: dict[str, float] = {}

    def say(self, *a):
        msg = " ".join(str(x) for x in a)
        print(msg, flush=True)
        self.log.write(f"{time.time():.3f} {msg}\n")
        self.log.flush()

    def snapshot(self, name: str):
        if self.cam is None:
            return None
        try:
            r = self.cam.snapshot(self.out / f"{name}.jpg")
            return r["path"]
        except Exception as exc:  # camera trouble never blocks a safe sequence
            self.say("snapshot failed:", exc)
            return None

    def check(self, st, *, base: dict | None = None):
        d = st.to_dict()
        if self.tilt0 is not None and abs(st.tilt - self.tilt0) > MAX_TILT_DEG:
            raise Abort(f"tilt moved {st.tilt - self.tilt0:+.1f} deg")
        for m in d["motors"]:
            if m["error"]:
                raise Abort(f"motor {m['role']} error {m['error']}")
            if base and m["role"] in base and not m["role"].startswith("arm"):
                if abs(m["pos"] - base[m["role"]]["pos"]) > MAX_WHEEL_RAD:
                    raise Abort(f"wheel {m['role']} travelled > {MAX_WHEEL_RAD} rad")
        return d

    def watch(self, seconds: float, base: dict, *, arm_guard: bool = False) -> list:
        """Poll status for `seconds`; returns [(t, tilt, motors)]."""
        trace = []
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            self.tx.require_control()
            st = self.link.status()
            self.check(st, base=base)
            mm = snap_motors(st)
            trace.append((round(time.monotonic(), 3), round(st.tilt, 2), mm))
            if arm_guard:
                for role in ("arm_left", "arm_right"):
                    if abs(mm[role]["torque"] - self.arm_torque0.get(role, 0.0)) > MAX_ARM_TORQUE:
                        raise Abort(f"{role} torque {mm[role]['torque']:+.2f} Nm (rest "
                                    f"{self.arm_torque0.get(role, 0.0):+.2f})")
            time.sleep(0.05)
        return trace

    def record(self, step: str, before: dict, after: dict, trace: list, extra: dict | None = None,
               snaps: dict | None = None):
        deltas = {r: round(after[r]["pos"] - before[r]["pos"], 3) for r in before}
        peak_vel = {r: round(max((t[2][r]["vel"] for t in trace), key=abs, default=0.0), 3) for r in before}
        peak_tq = {r: round(max((t[2][r]["torque"] for t in trace), key=abs, default=0.0), 3) for r in before}
        tilts = [t[1] for t in trace]
        res = dict(step=step, pos_delta=deltas, peak_vel=peak_vel, peak_torque=peak_tq,
                   tilt_range=[min(tilts), max(tilts)] if tilts else None, snaps=snaps or {}, **(extra or {}))
        self.results.append(res)
        self.say(f"[{step}] pos delta:", json.dumps(deltas), "peak vel:", json.dumps(peak_vel))
        return res

    # ------------------------------------------------------------------
    def drive_step(self, name: str, throttle: float, steering: float, seconds: float = 0.8):
        base = snap_motors(self.link.status())
        s0 = self.snapshot(f"{name}_before")
        self.tx.drive(throttle, steering)
        trace = self.watch(seconds, base)
        self.tx.drive(0.0, 0.0)
        trace += self.watch(1.5, base)
        after = snap_motors(self.link.status())
        s1 = self.snapshot(f"{name}_after")
        return self.record(name, base, after, trace, dict(throttle=throttle, steering=steering),
                           dict(before=s0, after=s1))

    def ramp_nudge(self, start: float, end: float, seconds: float, base: dict) -> list:
        trace = []
        n = max(1, int(seconds / 0.1))
        for i in range(1, n + 1):
            rad = start + (end - start) * i / n
            self.tx.set(arm_nudge=nudge_axis_for(rad))
            trace += self.watch(0.1, base, arm_guard=True)
        return trace

    def arm_step(self, name: str, rad: float):
        base = snap_motors(self.link.status())
        trace = []
        try:
            trace += self.ramp_nudge(0.0, rad, 1.5, base)
            trace += self.watch(1.0, base, arm_guard=True)
            held = snap_motors(self.link.status())
            s1 = self.snapshot(f"{name}_held")
        except Abort as exc:
            self.say(f"[{name}] guard: {exc}; returning nudge to 0")
            held = snap_motors(self.link.status())
            s1 = self.snapshot(f"{name}_guard")
            self.tx.set(arm_nudge=0.0)
            self.watch(1.5, base)
            self.record(name + "_guard", base, held, trace, dict(nudge_rad=rad, guard=str(exc)), dict(held=s1))
            return None
        res = self.record(name, base, held, trace, dict(nudge_rad=rad), dict(held=s1))
        trace2 = self.ramp_nudge(rad, 0.0, 1.5, base)
        trace2 += self.watch(1.0, base)
        back = snap_motors(self.link.status())
        self.record(name + "_return", held, back, trace2, dict(nudge_rad=0.0))
        return res


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("out", type=Path)
    ap.add_argument("--port", default=None)
    ap.add_argument("--no-camera", action="store_true")
    ap.add_argument("--phase", choices=("drive", "arms", "both"), default="both")
    ap.add_argument("--arm-rad", type=float, default=0.15)
    ap.add_argument("--stick", type=float, default=0.10)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    cam = None
    if not args.no_camera:
        from hoptools.camera import ProjectCamera
        cam = ProjectCamera()
    log = open(args.out / "log.txt", "a")

    with RobotLink(args.port) as link:
        link.connect()
        link.stream(status_hz=10, live=False)
        st = link.status()
        print("start:", json.dumps({k: st.to_dict()[k] for k in ("flag_names", "rc_source_name", "balance_state_name",
                                                                  "tilt", "voltage")}), flush=True)
        with JsonlRecorder(link, args.out / "telemetry.jsonl"), VirtualTransmitter(link) as tx:
            m = Mapper(link, tx, args.out, cam, log)
            tx.take_control()
            m.say("control granted")
            m.tilt0 = link.status().tilt
            try:
                if args.phase in ("drive", "both"):
                    tx.set(arm_speed=-1.0)
                    tx.arm(drive=True, arms=False)
                    m.say("drive armed")
                    time.sleep(1.0)
                    s = args.stick
                    m.drive_step("throttle_plus", +s, 0.0)
                    m.drive_step("throttle_minus", -s, 0.0)
                    m.drive_step("steer_plus", 0.0, +s)
                    m.drive_step("steer_minus", 0.0, -s)
                    tx.disarm()
                    m.say("drive disarmed")
                    time.sleep(1.0)
                if args.phase in ("arms", "both"):
                    tx.set(arm_speed=-1.0, arm_nudge=0.0)     # slow (30 RPM limit) before arming
                    tx.wait_frames(3)
                    tx.arm(drive=False, arms=True)
                    m.say("arms armed")
                    time.sleep(2.0)
                    rest = snap_motors(link.status())
                    m.arm_torque0 = {r: rest[r]["torque"] for r in ("arm_left", "arm_right")}
                    m.snapshot("arms_rest")
                    m.arm_step("nudge_plus", +args.arm_rad)
                    m.arm_step("nudge_minus", -args.arm_rad)
                    tx.disarm()
                    m.say("arms disarmed")
            except Abort as exc:
                m.say("ABORT:", exc)
                tx.drive(0.0, 0.0)
                tx.set(arm_nudge=0.0)
                tx.disarm()
            finally:
                (args.out / "results.json").write_text(json.dumps(m.results, indent=1))
        st = link.status()
        print("end:", json.dumps({k: st.to_dict()[k] for k in ("flag_names", "rc_source_name", "tilt")}), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
