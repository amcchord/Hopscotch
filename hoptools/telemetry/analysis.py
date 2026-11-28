"""Derived summaries, events, heuristic outcome and the ~10 Hz digest of a run.

Everything here is computed only from decoded samples and metadata.  The
outcome is a labelled heuristic: it always states its basis and confidence and
never claims more than the trace shows (see docs/TELEMETRY_FORMAT.md).
"""
from __future__ import annotations

import math
from typing import Any, Dict, Iterable, List, Optional, Sequence, Tuple

from . import schema
from .model import Run

BALANCING = 2
LOWERING = 4
# Lowering feature bits (2048, 4096, 8192, 32768) -> pilot_flags carries a phase.
LOWERING_FEATURES = 2048 | 4096 | 8192 | 32768
FALL_ERROR_DEG = 20.0          # |angle_err| at the final balancing sample that indicates a fall
EXCURSION_ENTER_DEG = 10.0     # tilt-excursion event hysteresis during Balancing
EXCURSION_EXIT_DEG = 5.0
MAX_EXCURSION_EVENTS = 20
MAX_GAP_EVENTS = 10
LEGACY_CAPACITIES = (1500, 3000)  # historical BALANCE_LOG_MAX_SAMPLES values
# End-reason strings written by the firmware (hardAbort/disengage/stopLog callers).
OPERATOR_STOP_REASONS = ("drive disarmed", "arms disarmed", "balance_switch_off", "serial disarm",
                         "serial arms disarm", "web disarm")
SAFETY_EXIT_REASONS = ("bailout_angle_error", "sustained_angle_error", "sustained_command_saturation",
                       "tilt out of range (fallen)", "extreme rate")
LOG_FULL_REASONS = ("duration_limit", "buffer_full")
FIRST_FLAG_EVENTS = ("capture_stable", "arms_returning", "ramp_complete", "startup_recovery_triggered",
                     "startup_unwind")
FIRST_DIAG_EVENTS = ("safety_exit", "arm_emergency", "deadman_soft", "deadman_hard", "imu_stale",
                     "can_tx_failed", "ramp_crisis", "start_recovery", "recovery_settled")
FIRST_PILOT_EVENTS = ("moving_or_braking", "fast_tip_run", "fast_lowering", "lowering_active")


def _r(value: Optional[float], digits: int = 3) -> Optional[float]:
    if value is None or isinstance(value, float) and (math.isnan(value) or math.isinf(value)):
        return None
    out = round(float(value), digits)
    return 0.0 if out == 0 else out


def _vals(rows: Iterable[Dict[str, Any]], name: str) -> List[float]:
    out = []
    for row in rows:
        value = row.get(name)
        if value is not None and not (isinstance(value, float) and math.isnan(value)):
            out.append(value)
    return out


def _max_abs(values: Sequence[float]) -> Optional[float]:
    return max((abs(v) for v in values), default=None)


def has_lowering_phase(run: Run) -> bool:
    return run.features is not None and bool(run.features & LOWERING_FEATURES) and run.has("pilot_flags")


def flags_meaningful(run: Run) -> bool:
    """True when ``flags`` carries today's bit meanings (binary era or July layout)."""
    return run.has("flags")


def _times(run: Run) -> List[int]:
    return [row["t_ms"] for row in run.rows]


def _durations(times: List[int]) -> List[float]:
    """Seconds attributed to each sample (time until the next sample; 0 for the last)."""
    if not times:
        return []
    gaps = [max(0, b - a) for a, b in zip(times, times[1:])]
    return [g / 1000.0 for g in gaps] + [0.0]


def summarize(run: Run) -> Dict[str, Any]:
    """Compact derived statistics (rounded, None-safe, only for recorded columns)."""
    rows = run.rows
    times = _times(run)
    out: Dict[str, Any] = {"samples": len(rows)}
    if not rows:
        return out
    durations = _durations(times)
    gaps = [b - a for a, b in zip(times, times[1:])]
    positive = sorted(g for g in gaps if g > 0)
    median = positive[len(positive) // 2] if positive else None
    out["t_first_ms"] = times[0]
    out["t_last_ms"] = times[-1]
    out["duration_s"] = _r((times[-1] - times[0]) / 1000.0)
    out["sample_rate_hz"] = _r(1000.0 / median, 2) if median else None
    timing: Dict[str, Any] = {"median_dt_ms": median}
    if gaps:
        worst = max(range(len(gaps)), key=lambda i: (gaps[i], -i))
        timing["max_gap_ms"] = gaps[worst]
        timing["max_gap_at_s"] = _r(times[worst + 1] / 1000.0)
        timing["gaps_over_2x_median"] = sum(1 for g in gaps if median and g > 2 * median)
    for name, key in (("inner_dt_max_us", "max_inner_dt_us"), ("update_age_ms", "max_update_age_ms"),
                      ("imu_age_ms", "max_imu_age_ms")):
        values = _vals(rows, name)
        if values:
            timing[key] = max(values)
    ages = _vals(rows, "feedback_age_l_ms") + _vals(rows, "feedback_age_r_ms")
    if ages:
        timing["max_wheel_feedback_age_ms"] = max(ages)
    out["timing"] = timing

    # -- states ------------------------------------------------------------
    states: Dict[str, Dict[str, Any]] = {}
    for row, seconds in zip(rows, durations):
        state = row.get("state")
        name = run.state_name(state) if state is not None else "unknown"
        entry = states.setdefault(name, {"s": 0.0, "first_at_s": _r(row["t_ms"] / 1000.0)})
        entry["s"] += seconds
    for entry in states.values():
        entry["s"] = _r(entry["s"])
    out["time_in_state"] = states
    balancing = [row for row in rows if row.get("state") == BALANCING]
    out["reached_balancing"] = bool(balancing)
    if balancing:
        out["first_balancing_at_s"] = _r(balancing[0]["t_ms"] / 1000.0)
        out["balancing_s"] = states.get("Balancing", {}).get("s")

    # -- tilt --------------------------------------------------------------
    tilt: Dict[str, Any] = {}
    roll = _vals(rows, "roll")
    if roll:
        tilt.update(roll_min=_r(min(roll)), roll_max=_r(max(roll)), roll_first=_r(roll[0]), roll_final=_r(roll[-1]))
    rate = _vals(rows, "roll_rate")
    if rate:
        tilt["roll_rate_max_abs"] = _r(_max_abs(rate))
    if balancing:
        err = _vals(balancing, "angle_err")
        if err:
            tilt["balancing_angle_err_max_abs"] = _r(_max_abs(err))
            tilt["balancing_angle_err_mean_abs"] = _r(sum(abs(e) for e in err) / len(err))
            tilt["balancing_angle_err_rms"] = _r(math.sqrt(sum(e * e for e in err) / len(err)))
            tilt["balancing_pct_within_2deg"] = _r(100.0 * sum(1 for e in err if abs(e) <= 2.0) / len(err), 1)
            tilt["final_balancing_angle_err"] = _r(err[-1])
        sp = _vals(balancing, "setpoint")
        if sp:
            tilt.update(balancing_setpoint_min=_r(min(sp)), balancing_setpoint_max=_r(max(sp)))
        broll = _vals(balancing, "roll")
        if broll:
            tilt.update(balancing_roll_min=_r(min(broll)), balancing_roll_max=_r(max(broll)))
    out["tilt"] = tilt

    # -- wheels ------------------------------------------------------------
    wheels: Dict[str, Any] = {}
    for name, key in (("motor_vel", "cmd_max_abs"), ("cmd_left", "cmd_left_max_abs"),
                      ("cmd_right", "cmd_right_max_abs")):
        values = _vals(rows, name)
        if values:
            wheels[key] = _r(_max_abs(values))
    vel = _vals(rows, "bl_vel") + _vals(rows, "br_vel")
    if vel:
        wheels["measured_vel_max_abs"] = _r(_max_abs(vel))
    torque = _vals(rows, "bl_torque") + _vals(rows, "br_torque")
    if torque:
        wheels["torque_max_abs"] = _r(_max_abs(torque))
    drift = _vals(rows, "meas_drift")
    if drift:
        wheels.update(drift_min=_r(min(drift)), drift_max=_r(max(drift)), drift_final=_r(drift[-1]))
    out["wheels"] = wheels

    # -- arms --------------------------------------------------------------
    arms: Dict[str, Any] = {}
    for side in ("l", "r"):
        pos = _vals(rows, f"arm_{side}")
        if pos:
            arms[f"arm_{side}_range"] = [_r(min(pos)), _r(max(pos))]
        tracking = [abs(row[f"arm_{side}"] - row[f"arm_{side}_tgt"]) for row in rows
                    if row.get(f"arm_{side}") is not None and row.get(f"arm_{side}_tgt") is not None]
        if tracking:
            arms[f"arm_{side}_tracking_err_max_abs"] = _r(max(tracking))
    avel = _vals(rows, "arm_l_vel") + _vals(rows, "arm_r_vel")
    if avel:
        arms["vel_max_abs"] = _r(_max_abs(avel))
    atorque = _vals(rows, "arm_l_torque") + _vals(rows, "arm_r_torque")
    if atorque:
        arms["torque_max_abs"] = _r(_max_abs(atorque))
    out["arms"] = arms

    # -- power and saturation ----------------------------------------------
    power: Dict[str, Any] = {}
    bus = [v for v in _vals(rows, "bus_voltage") if v > 0]
    if bus:
        power.update(bus_voltage_min=_r(min(bus), 2), bus_voltage_max=_r(max(bus), 2))
    current = _vals(rows, "total_current")
    if current:
        power["total_current_max"] = _r(max(current), 2)
    out["power"] = power
    saturation: Dict[str, Any] = {}
    sat = _vals(rows, "inner_sat_ticks")
    if sat:
        saturation["samples_with_inner_saturation"] = sum(1 for v in sat if v)
        saturation["inner_saturated_ticks"] = sum(sat)
    clamped = [1 for row in rows if row.get("motor_vel_raw") is not None and row.get("motor_vel") is not None
               and abs(row["motor_vel_raw"] - row["motor_vel"]) > 1e-6]
    if run.has("motor_vel_raw"):
        saturation["samples_wheel_command_clamped"] = len(clamped)
    out["saturation"] = saturation

    diag_counts: Dict[str, int] = {}
    for value in _vals(rows, "diag_flags"):
        for name in schema.decode_diag_flags(value):
            diag_counts[name] = diag_counts.get(name, 0) + 1
    if run.has("diag_flags"):
        out["diag_flag_samples"] = dict(sorted(diag_counts.items()))
    if flags_meaningful(run):
        flag_counts: Dict[str, int] = {}
        for value in _vals(rows, "flags"):
            for name in schema.decode_flags(value):
                flag_counts[name] = flag_counts.get(name, 0) + 1
        out["flag_samples"] = dict(sorted(flag_counts.items()))

    if has_lowering_phase(run):
        names = schema.lowering_phase_names(run.metadata)
        reached: List[str] = []
        for value in _vals(rows, "pilot_flags"):
            phase = schema.lower_phase(value)
            name = names.get(phase, f"phase_{phase}")
            if phase and name not in reached:
                reached.append(name)
        final = schema.lower_phase(rows[-1].get("pilot_flags"))
        out["lowering"] = {
            "phases_reached": reached,
            "final_phase": names.get(final, f"phase_{final}") if final is not None else None,
            "fast_lowering": any(v & 4096 for v in _vals(rows, "pilot_flags")),
        }
    markers = _vals(rows, "marker")
    if markers:
        out["markers_pressed"] = max(markers) - min(markers)
    return {k: v for k, v in out.items() if v != {}}


def events(run: Run) -> List[Dict[str, Any]]:
    """Chronological events, each with ``t_ms`` and ``t_s``."""
    rows = run.rows
    out: List[Tuple[int, int, Dict[str, Any]]] = []
    order = 0

    def add(t_ms: int, kind: str, **detail: Any) -> None:
        nonlocal order
        order += 1
        event = {"t_ms": t_ms, "t_s": _r(t_ms / 1000.0), "type": kind}
        event.update(detail)
        out.append((t_ms, order, event))

    if not rows:
        return []
    add(rows[0]["t_ms"], "log_start", state=run.state_name(rows[0].get("state")))
    previous = None
    for row in rows:
        state = row.get("state")
        if previous is not None and state != previous:
            add(row["t_ms"], "state", **{"from": run.state_name(previous), "to": run.state_name(state)})
        previous = state

    if flags_meaningful(run):
        seen = set()
        for row in rows:
            for name in schema.decode_flags(row.get("flags")):
                if name in FIRST_FLAG_EVENTS and name not in seen:
                    seen.add(name)
                    add(row["t_ms"], "flag_first_set", flag=name)
    if run.has("diag_flags"):
        seen = set()
        for row in rows:
            for name in schema.decode_diag_flags(row.get("diag_flags")):
                if name in FIRST_DIAG_EVENTS and name not in seen:
                    seen.add(name)
                    add(row["t_ms"], "diag_first_set", diag=name)
    if run.has("pilot_flags"):
        seen = set()
        for row in rows:
            decoded = schema.decode_pilot_flags(row.get("pilot_flags"))
            for name in FIRST_PILOT_EVENTS:
                if decoded.get(name) and name not in seen:
                    seen.add(name)
                    add(row["t_ms"], "pilot_first_set", flag=name)
    if has_lowering_phase(run):
        names = schema.lowering_phase_names(run.metadata)
        last = None
        for row in rows:
            phase = schema.lower_phase(row.get("pilot_flags"))
            if phase is None:
                continue
            if last is not None and phase != last:
                add(row["t_ms"], "lower_phase", **{"from": names.get(last, f"phase_{last}"),
                                                    "to": names.get(phase, f"phase_{phase}")})
            last = phase
    if run.has("marker"):
        last = None
        for row in rows:
            marker = row.get("marker")
            if marker is None:
                continue
            if last is not None and marker != last:
                add(row["t_ms"], "marker", count=marker)
            last = marker

    # Large tilt excursions while Balancing (hysteresis 10 deg in, 5 deg out).
    excursions: List[Dict[str, Any]] = []
    current: Optional[Dict[str, Any]] = None
    for row in rows:
        err = row.get("angle_err")
        if row.get("state") != BALANCING or err is None:
            if current is not None:
                current["ended"] = "left_balancing"
                current["end_t_ms"] = row["t_ms"]
                excursions.append(current)
                current = None
            continue
        if current is None and abs(err) >= EXCURSION_ENTER_DEG:
            current = {"start_t_ms": row["t_ms"], "peak_t_ms": row["t_ms"], "peak": err}
        elif current is not None:
            if abs(err) > abs(current["peak"]):
                current["peak"], current["peak_t_ms"] = err, row["t_ms"]
            if abs(err) < EXCURSION_EXIT_DEG:
                current["ended"] = "recovered"
                current["end_t_ms"] = row["t_ms"]
                excursions.append(current)
                current = None
    if current is not None:
        current["ended"] = "log_end"
        current["end_t_ms"] = rows[-1]["t_ms"]
        excursions.append(current)
    for excursion in excursions[:MAX_EXCURSION_EVENTS]:
        add(excursion["peak_t_ms"], "tilt_excursion", peak_angle_err_deg=_r(excursion["peak"], 2),
            start_s=_r(excursion["start_t_ms"] / 1000.0), end_s=_r(excursion["end_t_ms"] / 1000.0),
            ended=excursion["ended"])
    if len(excursions) > MAX_EXCURSION_EVENTS:
        add(excursions[MAX_EXCURSION_EVENTS]["peak_t_ms"], "tilt_excursions_truncated",
            omitted=len(excursions) - MAX_EXCURSION_EVENTS)

    times = _times(run)
    gaps = sorted(((b - a, i) for i, (a, b) in enumerate(zip(times, times[1:])) if b - a >= 100),
                  key=lambda g: (-g[0], g[1]))
    for gap, index in sorted(gaps[:MAX_GAP_EVENTS], key=lambda g: g[1]):
        add(times[index + 1], "sample_gap", gap_ms=gap)
    add(rows[-1]["t_ms"], "log_end", end_reason=run.end_reason or "not_recorded",
        state=run.state_name(rows[-1].get("state")))
    return [event for _, _, event in sorted(out, key=lambda item: (item[0], item[1]))]


def outcome(run: Run, summary: Dict[str, Any]) -> Dict[str, Any]:
    """Heuristic outcome label with its basis and confidence.

    Labels: never_balanced, fell, balancing_at_log_limit, stopped_while_balanced,
    ended_with_tilt_error, lowering_complete, lowering_aborted, ended_other, no_samples.
    """
    basis: List[str] = []
    if not run.rows:
        return {"label": "no_samples", "confidence": "high", "outcome_basis": ["no sample rows"], "heuristic": True}
    reason = run.end_reason
    balancing = [row for row in run.rows if row.get("state") == BALANCING]
    last = run.rows[-1]
    final_err = None
    if balancing and balancing[-1].get("angle_err") is not None:
        final_err = balancing[-1]["angle_err"]
    basis.append(f"end_reason={reason}" if reason else "end_reason not recorded (pre-binary log)")
    if balancing:
        basis.append(f"reached Balancing at {summary.get('first_balancing_at_s')} s, "
                     f"{summary.get('balancing_s')} s in Balancing")
    else:
        basis.append("state never reached Balancing")
    if final_err is not None:
        basis.append(f"last Balancing sample angle_err {final_err:.2f} deg at "
                     f"{balancing[-1]['t_ms'] / 1000.0:.2f} s")
    if last.get("roll") is not None:
        basis.append(f"final roll {last['roll']:.2f} deg in {run.state_name(last.get('state'))}")
    ramp_seen = None
    if flags_meaningful(run):
        ramp_seen = any(row.get("flags") is not None and row["flags"] & 0x40 for row in balancing)
    phase = None
    if balancing and ramp_seen is not None:
        phase = "after_ramp_complete" if ramp_seen else "before_ramp_complete (stand-up)"

    def done(label: str, confidence: str, **extra: Any) -> Dict[str, Any]:
        result = {"label": label, "confidence": confidence, "outcome_basis": basis, "heuristic": True}
        result.update(extra)
        return result

    if reason and reason.startswith("lower_"):
        if reason == "lower_complete":
            return done("lowering_complete", "high")
        return done("lowering_aborted", "high", detail=reason)
    if not balancing:
        if reason:
            basis.append("the firmware ended the log before balance engaged")
        return done("never_balanced", "high" if reason else "medium")
    fell_by_data = final_err is not None and abs(final_err) >= FALL_ERROR_DEG
    if reason in SAFETY_EXIT_REASONS or (reason or "").startswith("bailout"):
        if fell_by_data:
            basis.append(f"|angle_err| >= {FALL_ERROR_DEG:g} deg at the end confirms the fall")
        return done("fell", "high" if fell_by_data else "medium", phase=phase, detail=reason)
    if reason in LOG_FULL_REASONS:
        return done("balancing_at_log_limit", "high" if not fell_by_data else "medium")
    tilted = final_err is not None and abs(final_err) >= EXCURSION_ENTER_DEG
    if reason in OPERATOR_STOP_REASONS:
        if fell_by_data:
            basis.append("disarm recorded but the final tilt error indicates a fall")
            return done("fell", "medium", phase=phase)
        if tilted:
            basis.append(f"final |angle_err| >= {EXCURSION_ENTER_DEG:g} deg: the robot was not settled when disarmed")
        return done("stopped_while_balanced", "medium" if tilted else "high", detail=reason)
    if reason:
        if fell_by_data:
            basis.append(f"the firmware stopped for '{reason}' and |angle_err| >= {FALL_ERROR_DEG:g} deg indicates a fall")
            return done("fell", "medium", phase=phase, detail=reason)
        return done("ended_other", "medium", detail=reason)
    # Pre-binary logs: no end reason, infer from the final balancing samples.
    if fell_by_data:
        basis.append(f"|angle_err| >= {FALL_ERROR_DEG:g} deg at the last sample indicates a fall")
        return done("fell", "medium", phase=phase)
    if tilted:
        basis.append(f"final |angle_err| between {EXCURSION_ENTER_DEG:g} and {FALL_ERROR_DEG:g} deg: "
                     "a fall in progress and an operator stop cannot be told apart")
        return done("ended_with_tilt_error", "low")
    if len(run.rows) in LEGACY_CAPACITIES and last.get("state") == BALANCING:
        basis.append(f"row count {len(run.rows)} equals a historical log capacity; the log was probably full")
        return done("balancing_at_log_limit", "medium")
    basis.append("log ended while |angle_err| was below 10 deg; the stop cause was not recorded")
    return done("stopped_while_balanced", "low")


# ---------------------------------------------------------------------------
# Digest
# ---------------------------------------------------------------------------
DIGEST_COLUMNS = ("t_s", "state_name", "roll", "roll_rate", "setpoint", "angle_err", "motor_vel",
                  "wheel_vel_mean", "meas_drift", "arm_l", "arm_r", "arm_l_tgt", "arm_r_tgt",
                  "wheel_torque_mean", "arm_l_torque", "arm_r_torque", "lower_phase", "marker")
DIGEST_UNITS = {"t_s": "s", "state_name": "enum", "roll": "deg", "roll_rate": "deg/s", "setpoint": "deg",
                "angle_err": "deg", "motor_vel": "rad/s", "wheel_vel_mean": "rad/s", "meas_drift": "rad",
                "arm_l": "rad", "arm_r": "rad", "arm_l_tgt": "rad", "arm_r_tgt": "rad",
                "wheel_torque_mean": "Nm", "arm_l_torque": "Nm", "arm_r_torque": "Nm",
                "lower_phase": "enum", "marker": "count"}
_DIGEST_DIGITS = {"roll": 2, "roll_rate": 1, "setpoint": 2, "angle_err": 2, "motor_vel": 2, "wheel_vel_mean": 2,
                  "meas_drift": 2, "arm_l": 3, "arm_r": 3, "arm_l_tgt": 3, "arm_r_tgt": 3,
                  "wheel_torque_mean": 2, "arm_l_torque": 2, "arm_r_torque": 2}
DIGEST_PERIOD_MS = 100


def _mean2(row: Dict[str, Any], a: str, b: str) -> Optional[float]:
    if row.get(a) is None or row.get(b) is None:
        return None
    return (row[a] + row[b]) / 2.0


def _fmt(value: Optional[float], digits: int) -> str:
    if value is None or (isinstance(value, float) and math.isnan(value)):
        return ""
    text = "%.*f" % (digits, value)
    if float(text) == 0:
        text = "%.*f" % (digits, 0.0)
    return text


def digest_rows(run: Run) -> List[List[str]]:
    """About 10 Hz decimation (first sample in each 100 ms bucket) plus every
    sample where the state, lowering phase or marker changes, and the last sample."""
    rows = run.rows
    if not rows:
        return []
    lowering = has_lowering_phase(run)
    names = schema.lowering_phase_names(run.metadata)
    selected: List[int] = []
    bucket = None
    prev_key = None
    for i, row in enumerate(rows):
        key = (row.get("state"), schema.lower_phase(row.get("pilot_flags")) if lowering else None, row.get("marker"))
        this_bucket = row["t_ms"] // DIGEST_PERIOD_MS
        if this_bucket != bucket or key != prev_key or i == len(rows) - 1:
            selected.append(i)
        bucket, prev_key = this_bucket, key
    out = []
    for i in selected:
        row = rows[i]
        phase = schema.lower_phase(row.get("pilot_flags")) if lowering else None
        cells = {
            "t_s": "%.3f" % (row["t_ms"] / 1000.0),
            "state_name": run.state_name(row.get("state")),
            "wheel_vel_mean": _fmt(_mean2(row, "bl_vel", "br_vel"), 2),
            "wheel_torque_mean": _fmt(_mean2(row, "bl_torque", "br_torque"), 2),
            "lower_phase": names.get(phase, f"phase_{phase}") if phase is not None else "",
            "marker": "" if row.get("marker") is None else str(row["marker"]),
        }
        for name, digits in _DIGEST_DIGITS.items():
            if name not in cells:
                cells[name] = _fmt(row.get(name), digits)
        out.append([cells[c] for c in DIGEST_COLUMNS])
    return out
