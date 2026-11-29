#!/usr/bin/env python3
"""Lowering v14 evidence: rear-wheel acceleration caps and commit-time wheel speeds.

Run from the repository root: .venv/bin/python evidence/balance-lower/handoff-v14-20261128/analyze.py
Reads only the archived raw captures listed in telemetry/catalog.jsonl.
"""
import json
import math
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[3]
sys.path.insert(0, str(ROOT))
from hoptools.telemetry import load_file  # noqa: E402


def phase(d):
    return (int(d["pilot_flags"]) >> 8) & 15


def max_accel(rows, vel, cmd):
    best = slew = 0.0
    for a, b in zip(rows, rows[3:]):
        if a["state"] in (2, 4) and b["state"] in (2, 4):
            dt = (b["t_ms"] - a["t_ms"]) / 1000
            if 0 < dt <= 0.1:
                best = max(best, abs(b[vel] - a[vel]) / dt)
                slew = max(slew, abs(b[cmd] - a[cmd]) / dt)
    return best, slew


def main():
    runs = [json.loads(line) for line in (ROOT / "telemetry/catalog.jsonl").open()]
    print("run_id | end_reason | max accel L/R rad/s^2 | cmd slew L/R | prep lag RMS L/R | last cmd L/R | commit vel L/R | 160 ms peak L/R")
    for r in runs:
        if (r.get("schema") or 0) < 5 or not r.get("reached_balancing"):
            continue
        rows = load_file(ROOT / r["source_paths"][0]).rows
        if "bl_vel" not in rows[0]:
            continue
        aL, sL = max_accel(rows, "bl_vel", "cmd_left")
        aR, sR = max_accel(rows, "br_vel", "cmd_right")
        line = f"{r['run_id']} | {r['end_reason']} | {aL:.1f}/{aR:.1f} | {sL:.1f}/{sR:.1f}"
        idx = next((i for i, d in enumerate(rows) if i and phase(d) in (9, 10, 3) and phase(rows[i - 1]) == 2), None)
        if idx:
            pre = [d for d in rows[:idx] if phase(d) == 2]
            rms = lambda v: math.sqrt(sum(x * x for x in v) / len(v))
            post = rows[idx:idx + 8]
            line += (f" | {rms([d['cmd_left'] - d['bl_vel'] for d in pre]):.2f}/{rms([d['cmd_right'] - d['br_vel'] for d in pre]):.2f}"
                     f" | {rows[idx-1]['cmd_left']:.2f}/{rows[idx-1]['cmd_right']:.2f}"
                     f" | {rows[idx]['bl_vel']:.2f}/{rows[idx]['br_vel']:.2f}"
                     f" | {max(abs(d['bl_vel']) for d in post):.2f}/{max(abs(d['br_vel']) for d in post):.2f}")
        print(line)


if __name__ == "__main__":
    main()
