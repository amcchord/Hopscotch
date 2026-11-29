#!/usr/bin/env python3
"""Repeat fast stand-ups ("hops") over Bluetooth and score each one.

Each trial is scripts/link_standup_trial.py --fast (floor home, CH6 tip-up,
hands-off hold, normal supported lowering; video + telemetry + saved run).
The saved run is scored from its telemetry:

  success   reached Balancing, then settled (|angle err| < 1 deg and both rear
            wheels < 0.5 rad/s for 1 s) and no bailout before the lowering
  t_settled robot time from the stand-up request to that settled point
  landing   first 3 s of balancing: max |err|, max |wheel|, max |drift|

Between trials: a robot on its back is self-righted (link_self_right.py);
any other non-flat pose stops the batch. Stops after --max-fail consecutive
failures or at --min-volts. Writes output/hop-batch/<UTC>_<label>/summary.json.

usage: scripts/link_hop_batch.py LABEL [--trials 5] [--hold 8] [--normal]
"""
from __future__ import annotations

import argparse
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hoptools.link import RobotLink  # noqa: E402
from hoptools.telemetry import load_file  # noqa: E402

PY = str(ROOT / ".venv" / "bin" / "python")


def unwrap(tilt: float) -> float:
    return tilt + 360.0 if tilt < -90.0 else tilt


def robot_state(port=None) -> dict:
    with RobotLink(port) as link:
        link.connect()
        st = link.status()
        return dict(tilt=st.tilt, rate=st.rate, volts=st.voltage, balance=st.balance_state,
                    flags=st.to_dict()["flag_names"])


def score(bal_path: Path) -> dict:
    R = load_file(bal_path).rows
    out: dict = dict(samples=len(R))
    bal = [d for d in R if d["state"] == 2]
    if not bal:
        out.update(success=False, failure="never balanced")
        return out
    cap = bal[0]
    out["t_balancing"] = round(cap["t_ms"] / 1000, 2)
    out["capture_deg"] = round(cap["roll"], 2)
    home = [d for d in R if int(d["pilot_flags"]) & 8192]
    out["homing_s"] = round(len(home) * 0.02, 2)
    tip = [d for d in R if d["state"] == 1]
    out["tip_peak_dps"] = round(max(abs(d["roll_rate"]) for d in tip), 1) if tip else None
    settled = None
    for i, d in enumerate(bal):
        win = [x for x in bal[i:] if x["t_ms"] - d["t_ms"] <= 1000]
        if win[-1]["t_ms"] - d["t_ms"] >= 980 and all(
                abs(x["angle_err"]) < 1 and abs(x["bl_vel"]) < .5 and abs(x["br_vel"]) < .5 for x in win):
            settled = d
            break
    first3 = [d for d in bal if d["t_ms"] - cap["t_ms"] <= 3000]
    out["landing_err"] = round(max(abs(d["angle_err"]) for d in first3), 2)
    out["landing_wheel"] = round(max(max(abs(d["bl_vel"]), abs(d["br_vel"])) for d in first3), 2)
    out["landing_drift"] = round(max(abs(d["meas_drift"]) for d in first3), 2)
    out["t_settled"] = round(settled["t_ms"] / 1000, 2) if settled else None
    run = load_file(bal_path)
    out["end_reason"] = run.end_reason
    fell = run.end_reason and "bailout" in run.end_reason
    out["success"] = bool(settled) and not fell
    if not out["success"]:
        out["failure"] = run.end_reason or "did not settle"
    out["lowered"] = run.end_reason == "lower_complete"
    return out


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("label")
    ap.add_argument("--trials", type=int, default=5)
    ap.add_argument("--hold", type=float, default=8.0)
    ap.add_argument("--normal", action="store_true", help="normal-speed stand-up instead of CH6 fast")
    ap.add_argument("--fast-lower", action="store_true", help="CH6 HIGH at the lowering request (torque-gated fast laydown)")
    ap.add_argument("--max-fail", type=int, default=2)
    ap.add_argument("--min-volts", type=float, default=22.0)
    ap.add_argument("--port", default=None)
    args = ap.parse_args()

    stamp = time.strftime("%Y%m%dT%H%M%SZ", time.gmtime())
    out_dir = ROOT / "output" / "hop-batch" / f"{stamp}_{args.label}"
    out_dir.mkdir(parents=True, exist_ok=True)
    trials: list[dict] = []
    consecutive_fail = 0
    port = ["--port", args.port] if args.port else []

    def save() -> None:
        ok = [t for t in trials if t.get("success")]
        for t in trials:
            for key in ("dir_abs", "bal_abs"):
                t.get("trial", {}).pop(key, None)
        summary = dict(label=args.label, fast=not args.normal, fast_lower=args.fast_lower, hold=args.hold, trials=trials,
                       successes=len(ok), attempts=len(trials),
                       mean_t_settled=round(sum(t["t_settled"] for t in ok) / len(ok), 2) if ok else None)
        (out_dir / "summary.json").write_text(json.dumps(summary, indent=1))

    for n in range(1, args.trials + 1):
        s = robot_state(args.port)
        u = unwrap(s["tilt"])
        if s["volts"] <= args.min_volts + 0.05:
            print(f"battery {s['volts']:.2f} V at the {args.min_volts} V stop: ending batch", flush=True)
            break
        if 140 <= u <= 220:
            print("robot on its back: self-righting", flush=True)
            rc = subprocess.run([PY, str(ROOT / "scripts/link_self_right.py"), f"{args.label}-right{n}", *port]).returncode
            s = robot_state(args.port)
            if rc != 0 or abs(unwrap(s["tilt"])) > 20:
                print("self-right failed: stopping", flush=True)
                break
        elif abs(u) > 20 or abs(s["rate"]) > 3:
            print(f"robot not flat and still (tilt {s['tilt']:.1f}): stopping", flush=True)
            break
        label = f"{args.label}-{n}"
        cmd = [PY, str(ROOT / "scripts/link_standup_trial.py"), label, "--hold", str(args.hold), *port]
        if not args.normal:
            cmd.append("--fast")
        if args.fast_lower:
            cmd.append("--fast-lower")
        print(f"=== trial {n}: {' '.join(cmd[2:])}", flush=True)
        proc = subprocess.run(cmd, capture_output=True, text=True)
        last = [l for l in proc.stdout.splitlines() if l.startswith("{")]
        info = json.loads(last[-1]) if last else dict(error=proc.stdout[-500:] + proc.stderr[-500:])
        for key in ("dir", "bal"):            # keep summaries free of local absolute paths
            if isinstance(info.get(key), str) and info[key].startswith(str(ROOT)):
                info[key + "_abs"] = info[key]
                info[key] = str(Path(info[key]).relative_to(ROOT))
        trial = dict(n=n, label=label, start_volts=s["volts"], trial=info)
        bal = info.get("bal_abs") or info.get("bal")
        if bal and Path(bal).exists() and info.get("samples", 0) > 50 and not info.get("stand_up_error", "").startswith("tip-up refused"):
            trial.update(score(Path(bal)))
        else:
            trial.update(success=False, failure=info.get("stand_up_error") or info.get("error") or "no run")
        trials.append(trial)
        save()
        print(json.dumps({k: trial.get(k) for k in ("n", "success", "failure", "t_balancing", "t_settled",
                                                   "capture_deg", "landing_err", "landing_wheel",
                                                   "landing_drift", "tip_peak_dps", "lowered")}), flush=True)
        consecutive_fail = 0 if trial.get("success") else consecutive_fail + 1
        if consecutive_fail >= args.max_fail:
            print(f"{consecutive_fail} consecutive failures: stopping", flush=True)
            break
        time.sleep(2.0)
    save()
    ok = [t for t in trials if t.get("success")]
    print(f"SUMMARY {len(ok)}/{len(trials)} succeeded; out {out_dir}", flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
