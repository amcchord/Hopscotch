"""Canonical Hopscotch balance-telemetry field dictionary and binary layouts.

This module is the single source of truth for what every telemetry column
means.  It mirrors ``BalanceSample`` / ``BalanceLogConfigSnapshot`` in
``src/balance_telemetry.h``, ``BalanceLogFileHeader`` in
``src/balance_controller.cpp`` and the CSV export written by
``BalanceController::dumpLog``.  ``tests/test_telemetry_format.py`` compiles the
firmware headers and checks the offsets below against the C++ compiler.

Canonical column names are exactly the current firmware CSV export names.
Historical CSV layouts (April-July 2026, before the binary log) are mapped onto
them only where the firmware source proves the meaning is the same; every
other historical column is kept as ``legacy_<name>`` (see ``LEGACY_LAYOUTS``).
Standard library only.
"""
from __future__ import annotations

import struct
from dataclasses import dataclass, field
from typing import Any, Dict, List, Optional, Tuple

# ---------------------------------------------------------------------------
# Binary constants
# ---------------------------------------------------------------------------
BAL_MAGIC = 0x324C4142            # b"BAL2" read little-endian
CURRENT_SCHEMA = 14               # BALANCE_LOG_SCHEMA_VERSION in balance_controller.cpp
MIN_BINARY_SCHEMA = 2
SAMPLE_SIZE_V2 = 220
SAMPLE_SIZE_V3 = 236
SAMPLE_SIZE_V4 = 240              # schemas 4-14 share this layout
HEADER_SIZE = 388                 # sizeof(BalanceLogFileHeader) on xtensa and host clang
CONFIG_SNAPSHOT_SIZE = 224
MAX_SAMPLES = 6000                # BALANCE_LOG_MAX_SAMPLES (firmware refuses larger files)
FNV_OFFSET = 2166136261
FNV_PRIME = 16777619

# Every feature bit of BalanceLogFileHeader.reserved ("telemetry_features"),
# as interpreted by dumpLog.  Values describe the algorithm version that wrote
# the stored run, never the downloader's firmware.
FEATURE_BITS: Dict[int, str] = {
    0: "imu_age_ms column recorded",
    1: "wheel feedback ranges: velocity 50 rad/s, torque 5.5 Nm",
    2: "CAN receive 200 Hz, front hold 50 Hz",
    3: "capture trim bounds absolute",
    4: "startup recovery wheel_velocity_learning_v1 (config.reserved holds speed/force/confirm)",
    5: "startup recoil confirmed_unwind_v1 (flags bit 0x01)",
    6: "pilot intent fields recorded (standing drive v1)",
    7: "standing drive v2 velocity response",
    8: "pilot_arm recorded (standing drive v3 acceleration arms)",
    9: "standing drive v4 damped acceleration arms",
    10: "standing drive v5 progressive braking",
    11: "lowering experimental_ch11_supported_v1",
    12: "lowering forward catch v2",
    13: "lowering forward catch v3",
    14: "CH6 fast tip-up (pilot_flags 128 marks a fast run)",
    15: "lowering forward catch v4+ (schema 5-14 select v5-v14 policy text)",
}

BALANCE_STATES: Dict[int, str] = {
    0: "Idle",
    1: "TippingUp",
    2: "Balancing",
    3: "ReturningArms",
    4: "Lowering",
}

# Current (schema >= 5 with feature bit 15) names from dumpLog's
# "# lowering_phases=" line.  Older exports name some phases differently; use
# lowering_phase_names(metadata) to honour the run's own line when present.
LOWERING_PHASES: Dict[int, str] = {
    0: "idle", 1: "stopping", 2: "forward_preparing", 3: "descending",
    4: "ground_hold", 5: "retracting", 6: "canceling", 7: "complete",
    8: "fault", 9: "committing", 10: "catching",
}

ARM_STAGES: Dict[int, str] = {0: "READY", 1: "ACTIVE", 2: "HANDOFF", 3: "COOLDOWN"}

# BalanceSample.flags (schema >= 2 and the July 2026 legacy CSV, which used
# bits 0x02-0x40 with these meanings; 0x01/0x80 did not exist then and read 0).
FLAG_BITS: Dict[int, str] = {
    0x01: "startup_unwind",        # startup recoil multiplier > 1
    0x02: "safety_err_timing",     # angle-error bailout timer running
    0x04: "safety_rate_timing",    # tilt-rate bailout timer running
    0x08: "safety_sat_timing",     # wheel-saturation bailout timer running
    0x10: "capture_stable",
    0x20: "arms_returning",
    0x40: "ramp_complete",
    0x80: "startup_recovery_triggered",
}

# BalanceDiagFlag in src/balance_controller.h
DIAG_BITS: Dict[int, str] = {
    0x0001: "inner_saturated", 0x0002: "deadman_soft", 0x0004: "deadman_hard",
    0x0008: "feedback_grace", 0x0010: "glide_boost", 0x0020: "ramp_crisis",
    0x0040: "arm_emergency", 0x0080: "sp_clamped", 0x0100: "yaw_clamped",
    0x0200: "safety_exit", 0x0400: "imu_stale", 0x0800: "can_tx_failed",
    0x1000: "start_recovery", 0x2000: "recovery_boost", 0x4000: "recovery_limit",
    0x8000: "recovery_settled",
}

# pilot_flags bits (logSample): bits 8-11 carry the lowering phase.
PILOT_FLAG_BITS: Dict[int, str] = {
    1: "ready", 2: "moving_or_braking", 4: "turning", 8: "fresh_rc_input",
    16: "drive_active_or_handoff", 32: "fast_braking", 64: "lowering_active",
    128: "fast_tip_run", 4096: "fast_lowering", 8192: "arm_floor_homing",
}
LOWER_PHASE_SHIFT = 8
LOWER_PHASE_MASK = 15


def _bits(value: Optional[int], table: Dict[int, str]) -> List[str]:
    if value is None:
        return []
    value = int(value)
    names = [name for bit, name in table.items() if value & bit]
    unknown = value & ~sum(table)
    if unknown:
        names.append(f"unknown_0x{unknown:X}")
    return names


def decode_flags(value: Optional[int]) -> List[str]:
    """Names of the set ``flags`` bits (current meaning, see FLAG_BITS)."""
    return _bits(value, FLAG_BITS)


def decode_diag_flags(value: Optional[int]) -> List[str]:
    """Names of the set ``diag_flags`` bits (BalanceDiagFlag)."""
    return _bits(value, DIAG_BITS)


def decode_features(value: Optional[int]) -> List[str]:
    """Descriptions of the set ``telemetry_features`` (header.reserved) bits."""
    if value is None:
        return []
    return [f"bit{bit}: {text}" for bit, text in FEATURE_BITS.items() if int(value) >> bit & 1]


def lower_phase(pilot_flags: Optional[int]) -> Optional[int]:
    """Lowering phase number ``(pilot_flags >> 8) & 15`` or None when unknown."""
    if pilot_flags is None:
        return None
    return (int(pilot_flags) >> LOWER_PHASE_SHIFT) & LOWER_PHASE_MASK


def decode_pilot_flags(value: Optional[int], phase_names: Optional[Dict[int, str]] = None) -> Dict[str, Any]:
    """Decode ``pilot_flags``: every named bit as a bool plus the lowering phase.

    >>> decode_pilot_flags(2632)["lower_phase_name"]   # 2048|512|64|8 -> phase 10
    'catching'
    """
    names = phase_names or LOWERING_PHASES
    if value is None:
        return {"known": False}
    value = int(value)
    out: Dict[str, Any] = {"known": True, "value": value}
    for bit, name in PILOT_FLAG_BITS.items():
        out[name] = bool(value & bit)
    phase = lower_phase(value)
    out["lower_phase"] = phase
    out["lower_phase_name"] = names.get(phase, f"phase_{phase}")
    known = sum(PILOT_FLAG_BITS) | (LOWER_PHASE_MASK << LOWER_PHASE_SHIFT)
    if value & ~known:
        out["unknown_bits"] = value & ~known
    return out


def lowering_phase_names(metadata: Optional[Dict[str, str]]) -> Dict[int, str]:
    """Phase names from the run's own ``# lowering_phases=`` line, else current names."""
    text = (metadata or {}).get("lowering_phases")
    if not text:
        return dict(LOWERING_PHASES)
    names: Dict[int, str] = {}
    for token in text.split():
        number, _, name = token.partition(":")
        if number.isdigit() and name:
            names[int(number)] = name
    return names or dict(LOWERING_PHASES)


# ---------------------------------------------------------------------------
# Field dictionary
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class Field:
    name: str
    type: str                  # uint8/uint16/uint32/float32 (binary) or int/float/str
    unit: str
    description: str
    csv_format: str = ""       # printf format used by the firmware CSV export
    provided_by: str = ""      # which schemas/layouts provide it
    aliases: Tuple[str, ...] = ()   # historical names mapped onto this field with certainty
    notes: str = ""
    enum: str = ""             # name of the decoding table, when one applies

    @property
    def is_int(self) -> bool:
        return self.type.startswith("uint") or self.type == "int"

    def as_dict(self) -> Dict[str, Any]:
        out = {"name": self.name, "type": self.type, "unit": self.unit,
               "description": self.description, "provided_by": self.provided_by}
        if self.csv_format:
            out["csv_format"] = self.csv_format
        if self.aliases:
            out["historical_aliases"] = list(self.aliases)
        if self.enum:
            out["enum"] = self.enum
        if self.notes:
            out["notes"] = self.notes
        return out


_B = "BAL2 schema 2-14"
_LEGACY_ALL = "legacy CSV 2026-04-08..2026-07-03 (all layouts)"
_LEGACY_ARM_TGT = "legacy CSV layouts apr12b, apr12c, apr12d, jul02"
_LEGACY_DRIFT = "legacy CSV layouts apr09a..jul02 (not apr08)"

# (name, struct code, unit, csv format, description, provided_by, aliases, notes, enum)
# Order is BalanceSample member order; the struct codes build the binary layout.
_SAMPLE_SPEC: List[Tuple[str, str, str, str, str, str, Tuple[str, ...], str, str]] = [
    ("t_ms", "I", "ms", "%lu", "Milliseconds since this telemetry log started.", _B + "; " + _LEGACY_ALL, ("t_ms",), "", ""),
    ("sample_dt_ms", "H", "ms", "%u", "Time since the previous logged sample (0 on the first; saturates at 65535).", _B, (), "", ""),
    ("inner_dt_max_us", "H", "us", "%u", "Longest interval between 200 Hz inner balance-loop ticks in this sample window.", _B, (), "", ""),
    ("feedback_age_l_ms", "H", "ms", "%u", "Age of the newest rear-left wheel feedback frame when sampled.", _B, (), "", ""),
    ("feedback_age_r_ms", "H", "ms", "%u", "Age of the newest rear-right wheel feedback frame when sampled.", _B, (), "", ""),
    ("update_age_ms", "H", "ms", "%u", "Age of the latest 50 Hz control update seen by the inner loop (deadman input).", _B, (), "", ""),
    ("marker", "H", "count", "%u", "Operator event-marker counter; increments each time a marker is pressed during logging.", _B, (), "", ""),
    ("diag_flags", "H", "bitfield", "%u", "Inner/outer-loop diagnostic bits (see DIAG_BITS).", _B, (), "", "DIAG_BITS"),
    ("state", "B", "enum", "%u", "Balance state machine state (see BALANCE_STATES).", _B + "; " + _LEGACY_ALL, ("state",),
     "Enum values 0-3 are unchanged since April 2026; 4 (Lowering) was appended in September.", "BALANCE_STATES"),
    ("flags", "B", "bitfield", "%u", "Controller status bits (see FLAG_BITS).", _B + "; legacy CSV layout jul02", ("flags (jul02 layout only)",),
     "July 2026 firmware set only bits 0x02-0x40 with today's meaning. April layouts used different bit meanings and are kept as legacy_flags.", "FLAG_BITS"),
    ("arm_stage", "B", "enum", "%u", "Arm-assist engagement stage (see ARM_STAGES).", _B, (), "", "ARM_STAGES"),
    ("inner_ticks", "B", "count", "%u", "Number of 200 Hz inner-loop ticks in this sample window (nominally 4).", _B, (), "", ""),
    ("inner_sat_ticks", "B", "count", "%u", "Inner-loop ticks in this window whose wheel command hit the speed clamp.", _B, (), "", ""),
    ("imu_age_ms", "B", "ms", "%u", "Maximum IMU sample age in this window, saturated at 255.", _B + " when telemetry_features bit 0", (),
     "Empty when feature bit 0 is absent (unknown, not zero).", ""),
    ("roll", "f", "deg", "%.3f", "Filtered body tilt about the wheel axle (complementary filter); about 82-88 deg when balancing, near 0 lying on the ground.",
     _B + "; " + _LEGACY_ALL, ("roll",), "Legacy layouts printed 2 decimals.", ""),
    ("roll_rate", "f", "deg/s", "%.3f", "Body tilt rate used by the controller (filtered gyro; a fast-tau rate during lowering and fast tip-up).",
     _B + "; " + _LEGACY_ALL, ("roll_rate",), "", ""),
    ("accel_angle", "f", "deg", "%.3f", "Accelerometer-only tilt atan2(ay, az).", _B, (), "", ""),
    ("gyro_raw", "f", "deg/s", "%.3f", "Unfiltered gyro x-axis rate.", _B, (), "", ""),
    ("accel_norm", "f", "g", "%.4f", "Accelerometer magnitude (about 1 g at rest).", _B, (), "", ""),
    ("setpoint", "f", "deg", "%.3f", "Effective balance setpoint tilt; 0 outside the Balancing state.", _B + "; " + _LEGACY_ALL, ("setpoint",),
     "Outside Balancing, April 2026 layouts (apr08..apr12d) logged the internal _setpoint variable (often 0) instead of a forced 0.", ""),
    ("angle_err", "f", "deg", "%.3f", "setpoint minus filtered tilt, as used by the inner PD loop.", _B + "; " + _LEGACY_ALL, ("angle_err",),
     "Same sign convention (setpoint - tilt) in every firmware version.", ""),
    ("base_sp", "f", "deg", "%.3f", "Scheduled base setpoint after slew limiting.", _B, (), "", ""),
    ("raw_base_sp", "f", "deg", "%.3f", "Scheduled base setpoint before slew limiting (arm-pose curve).", _B, (), "", ""),
    ("capture_shift", "f", "deg", "%.3f", "Setpoint shift applied at capture (tip-up to balance handoff).", _B, (), "", ""),
    ("run_curve_shift", "f", "deg", "%.3f", "Per-run setpoint-curve shift.", _B, (), "", ""),
    ("motor_vel_raw", "f", "rad/s", "%.3f", "Inner-loop rear-wheel velocity command before the speed clamp.", _B, (), "", ""),
    ("motor_vel", "f", "rad/s", "%.3f", "Rear-wheel common-mode velocity command after the speed clamp.", _B + "; " + _LEGACY_ALL, ("motor_vel",),
     "Before July 2026 (CSP era) the same clamped PD velocity was integrated into position targets instead of being sent as a speed command.", ""),
    ("cmd_left", "f", "rad/s", "%.3f", "Rear-left wheel speed command after yaw mixing.", _B, (), "", ""),
    ("cmd_right", "f", "rad/s", "%.3f", "Rear-right wheel speed command after yaw mixing.", _B, (), "", ""),
    ("sp_offset", "f", "deg", "%.4f", "Rate-limited setpoint offset from the velocity/position outer loop.", _B + "; legacy CSV layout jul02", ("sp_offset",), "", ""),
    ("sp_offset_target", "f", "deg", "%.4f", "Outer-loop setpoint-offset target before rate limiting.", _B, (), "", ""),
    ("target_vel", "f", "rad/s", "%.4f", "Outer-loop target wheel velocity (pilot request or drift correction).", _B + "; legacy CSV layout jul02", ("target_vel",), "", ""),
    ("filtered_vel", "f", "rad/s", "%.4f", "Filtered measured rear-wheel velocity.", _B, (), "", ""),
    ("vel_err", "f", "rad/s", "%.4f", "filtered_vel minus target_vel.", _B, (), "", ""),
    ("vel_integral", "f", "deg", "%.4f", "Integral term of the velocity outer loop (setpoint offset).", _B, (), "", ""),
    ("vel_p_term", "f", "deg", "%.4f", "Proportional term of the velocity outer loop.", _B, (), "", ""),
    ("pos_gate", "f", "fraction", "%.4f", "Outer-loop authority gate from tilt error (1 = full authority).", _B, (),
     "The 2026-04-11 legacy pos_gate column is kept as legacy_pos_gate (its firmware source is not in Git).", ""),
    ("shed", "f", "fraction", "%.4f", "High-speed shed factor for outer-loop P authority (1 = full).", _B, (), "", ""),
    ("bl_pos", "f", "rad", "%.3f", "Rear-left wheel motor position feedback.", _B + "; " + _LEGACY_ALL, ("bl_pos",), "", ""),
    ("br_pos", "f", "rad", "%.3f", "Rear-right wheel motor position feedback.", _B + "; " + _LEGACY_ALL, ("br_pos",), "", ""),
    ("bl_vel", "f", "rad/s", "%.3f", "Rear-left wheel measured velocity.", _B + "; " + _LEGACY_ALL, ("bl_vel",), "", ""),
    ("br_vel", "f", "rad/s", "%.3f", "Rear-right wheel measured velocity.", _B + "; " + _LEGACY_ALL, ("br_vel",), "", ""),
    ("bl_torque", "f", "Nm", "%.3f", "Rear-left wheel measured torque.", _B, (), "", ""),
    ("br_torque", "f", "Nm", "%.3f", "Rear-right wheel measured torque.", _B, (), "", ""),
    ("arm_l", "f", "rad", "%.3f", "Left arm motor position feedback.", _B + "; " + _LEGACY_ALL, ("arm_l",), "", ""),
    ("arm_r", "f", "rad", "%.3f", "Right arm motor position feedback.", _B + "; " + _LEGACY_ALL, ("arm_r",), "", ""),
    ("arm_l_tgt", "f", "rad", "%.3f", "Left arm position target.", _B + "; " + _LEGACY_ARM_TGT, ("arm_l_tgt",), "", ""),
    ("arm_r_tgt", "f", "rad", "%.3f", "Right arm position target.", _B + "; " + _LEGACY_ARM_TGT, ("arm_r_tgt",), "", ""),
    ("arm_l_vel", "f", "rad/s", "%.3f", "Left arm measured velocity.", _B, (), "", ""),
    ("arm_r_vel", "f", "rad/s", "%.3f", "Right arm measured velocity.", _B, (), "", ""),
    ("arm_l_torque", "f", "Nm", "%.3f", "Left arm measured torque.", _B, (), "", ""),
    ("arm_r_torque", "f", "Nm", "%.3f", "Right arm measured torque.", _B, (), "", ""),
    ("meas_drift", "f", "rad", "%.3f", "Mean rear-wheel position minus its value at balance engage (odometry drift).", _B + "; " + _LEGACY_DRIFT, ("meas_drift",), "", ""),
    ("meas_vel", "f", "rad/s", "%.3f", "Mean rear-wheel measured velocity (updated while Balancing).", _B + "; " + _LEGACY_DRIFT, ("meas_vel",), "", ""),
    ("arm_tip_frac", "f", "fraction", "%.4f", "Measured arm pose projected on the calibrated tip axis.", _B, (), "", ""),
    ("arm_assist_frac", "f", "fraction", "%.4f", "Arm-assist command as a center-axis fraction.", _B, (), "", ""),
    ("arm_assist_vel", "f", "rad/s", "%.4f", "Filtered velocity error driving arm assist.", _B, (), "", ""),
    ("arm_demand", "f", "fraction", "%.4f", "Arm-assist demand (center fraction) before the engagement state machine.", _B, (), "", ""),
    ("arm_calm_ms", "f", "ms", "%.1f", "Accumulated calm time used to re-arm arm assist.", _B, (), "", ""),
    ("yaw_diff", "f", "rad", "%.3f", "Rear-wheel position difference relative to the heading lock.", _B, (), "", ""),
    ("yaw_corr", "f", "rad/s", "%.3f", "Yaw-sync correction mixed into the wheel commands.", _B, (), "", ""),
    ("bus_voltage", "f", "V", "%.2f", "Motor bus voltage.", _B, (), "", ""),
    ("total_current", "f", "A", "%.2f", "Total motor current.", _B, (), "", ""),
    ("pilot_forward", "f", "stick", "%.4f", "Pilot forward/back stick (CH2), normalized -1..1 after deadband.", "BAL2 schema 3-14 when telemetry_features bit 6", (), "", ""),
    ("pilot_steering", "f", "stick", "%.4f", "Pilot steering stick (CH1), normalized -1..1 after deadband.", "BAL2 schema 3-14 when telemetry_features bit 6", (), "", ""),
    ("pilot_turn", "f", "rad/s", "%.4f", "Shaped pilot turn-rate command (wheel differential).", "BAL2 schema 3-14 when telemetry_features bit 6", (), "", ""),
    ("pilot_flags", "I", "bitfield", "%lu", "Pilot/lowering status bits; lowering phase = (pilot_flags >> 8) & 15 (see decode_pilot_flags).",
     "BAL2 schema 3-14 when telemetry_features bit 6", (), "", "PILOT_FLAG_BITS"),
    ("pilot_arm", "f", "fraction", "%.5f", "Planned arm center fraction after recovery priority, before the arm output filter.",
     "BAL2 schema 4-14 when telemetry_features bit 8", (), "", ""),
]

_TYPE_NAMES = {"I": "uint32", "H": "uint16", "B": "uint8", "f": "float32"}

SAMPLE_FIELDS: Tuple[str, ...] = tuple(spec[0] for spec in _SAMPLE_SPEC)
SAMPLE_STRUCT = struct.Struct("<" + "".join(spec[1] for spec in _SAMPLE_SPEC))
assert SAMPLE_STRUCT.size == SAMPLE_SIZE_V4, SAMPLE_STRUCT.size
_V3_COUNT = SAMPLE_FIELDS.index("pilot_arm")
_V2_COUNT = SAMPLE_FIELDS.index("pilot_forward")
SAMPLE_STRUCT_V3 = struct.Struct("<" + "".join(spec[1] for spec in _SAMPLE_SPEC[:_V3_COUNT]))
SAMPLE_STRUCT_V2 = struct.Struct("<" + "".join(spec[1] for spec in _SAMPLE_SPEC[:_V2_COUNT]))
assert SAMPLE_STRUCT_V3.size == SAMPLE_SIZE_V3 and SAMPLE_STRUCT_V2.size == SAMPLE_SIZE_V2


def _offsets(codes: List[Tuple[str, str]]) -> Dict[str, int]:
    out, prefix = {}, "<"
    for name, code in codes:
        out[name] = struct.calcsize(prefix)
        prefix += code
    return out


# Byte offset of every BalanceSample member (checked against the compiler).
SAMPLE_OFFSETS: Dict[str, int] = _offsets([(s[0], s[1]) for s in _SAMPLE_SPEC])

FIELDS: Dict[str, Field] = {
    name: Field(name, _TYPE_NAMES[code], unit, desc, fmt, provided, aliases, notes, enum)
    for name, code, unit, fmt, desc, provided, aliases, notes, enum in _SAMPLE_SPEC
}

# Column order of the current firmware CSV export (dumpLog).  This is also the
# canonical column order of HTF samples.csv.
CSV_COLUMNS: Tuple[str, ...] = (
    "t_ms", "sample_dt_ms", "inner_dt_max_us", "inner_ticks", "inner_sat_ticks", "state", "flags",
    "diag_flags", "marker", "roll", "roll_rate", "accel_angle", "gyro_raw", "accel_norm", "setpoint",
    "angle_err", "base_sp", "raw_base_sp", "capture_shift", "run_curve_shift", "motor_vel_raw",
    "motor_vel", "cmd_left", "cmd_right", "sp_offset", "sp_offset_target", "target_vel",
    "filtered_vel", "vel_err", "vel_integral", "vel_p_term", "pos_gate", "shed", "bl_pos", "br_pos",
    "bl_vel", "br_vel", "bl_torque", "br_torque", "feedback_age_l_ms", "feedback_age_r_ms", "arm_l",
    "arm_r", "arm_l_tgt", "arm_r_tgt", "arm_l_vel", "arm_r_vel", "arm_l_torque", "arm_r_torque",
    "arm_tip_frac", "arm_assist_frac", "arm_assist_vel", "arm_demand", "arm_calm_ms", "arm_stage",
    "meas_drift", "meas_vel", "yaw_diff", "yaw_corr", "update_age_ms", "bus_voltage",
    "total_current", "imu_age_ms", "pilot_forward", "pilot_steering", "pilot_turn", "pilot_flags",
    "pilot_arm",
)
CANONICAL_COLUMNS = CSV_COLUMNS
assert sorted(CSV_COLUMNS) == sorted(SAMPLE_FIELDS)
INT_FIELDS = frozenset(name for name, f in FIELDS.items() if f.is_int)

# ---------------------------------------------------------------------------
# File header and configuration snapshot
# ---------------------------------------------------------------------------
# (name, struct code) of BalanceLogFileHeader up to the config snapshot.
HEADER_SPEC: List[Tuple[str, str]] = [
    ("magic", "I"), ("schema_version", "H"), ("header_size", "H"), ("sample_size", "H"),
    ("reserved", "H"), ("sample_count", "I"), ("start_uptime_ms", "I"), ("end_uptime_ms", "I"),
    ("checksum", "I"), ("build_date", "12s"), ("build_time", "9s"), ("test_note", "64s"),
    ("end_reason", "48s"), ("_pad", "3x"),
]
CONFIG_OFFSET = 164

# (name, struct code, csv format) of BalanceLogConfigSnapshot in member order.
CONFIG_SPEC: List[Tuple[str, str, str]] = [
    ("inner_kp", "f", "%.4f"), ("inner_kd", "f", "%.4f"), ("drift_vel_kp", "f", "%.4f"),
    ("drift_max_vel", "f", "%.2f"), ("ramp_drift_kp", "f", "%.4f"), ("ramp_drift_max_vel", "f", "%.2f"),
    ("vel_sp_kp", "f", "%.4f"), ("vel_sp_kp_low", "f", "%.4f"), ("vel_sp_knee", "f", "%.4f"),
    ("vel_sp_ki", "f", "%.4f"), ("sp_offset_max", "f", "%.2f"), ("ramp_sp_offset_max", "f", "%.2f"),
    ("sp_offset_rate", "f", "%.2f"), ("vel_filter_alpha", "f", "%.4f"), ("pos_gate_err", "f", "%.2f"),
    ("shed_vel_start", "f", "%.2f"), ("shed_vel_full", "f", "%.2f"), ("stored_trim", "f", "%.4f"),
    ("glide_vel_err", "f", "%.2f"), ("glide_ki_boost", "f", "%.2f"), ("speed_acc_rad", "f", "%.2f"),
    ("speed_current_limit", "f", "%.2f"), ("base_sp_fwd", "f", "%.2f"), ("base_sp_tip", "f", "%.2f"),
    ("base_sp_center", "f", "%.2f"), ("base_sp_rate_max", "f", "%.2f"), ("ramp_vel_slow", "f", "%.2f"),
    ("comp_alpha", "f", "%.4f"), ("max_drive_speed", "f", "%.2f"), ("arm_return_speed", "f", "%.2f"),
    ("arm_assist_thresh", "f", "%.2f"), ("arm_assist_gain", "f", "%.2f"), ("arm_range_pos", "f", "%.2f"),
    ("arm_range_neg", "f", "%.2f"), ("arm_tau_in", "f", "%.3f"), ("arm_tau_out", "f", "%.3f"),
    ("arm_emergency_cmd_frac", "f", "%.2f"), ("yaw_sync_kp", "f", "%.2f"), ("yaw_sync_max", "f", "%.2f"),
    ("capture_settle_ms", "I", "%lu"), ("arm_hold_max_ms", "I", "%lu"), ("log_duration_ms", "I", "%lu"),
    ("balance_loop_hz", "H", "%u"), ("control_loop_hz", "H", "%u"), ("curve_len", "B", "%u"),
    ("config_reserved", "3s", ""), ("curve_frac", "6f", ""), ("curve_sp", "6f", ""),
]
HEADER_STRUCT = struct.Struct("<" + "".join(code for _, code in HEADER_SPEC))
CONFIG_STRUCT = struct.Struct("<" + "".join(code for _, code, _ in CONFIG_SPEC))
assert HEADER_STRUCT.size == CONFIG_OFFSET, HEADER_STRUCT.size
assert CONFIG_STRUCT.size == CONFIG_SNAPSHOT_SIZE, CONFIG_STRUCT.size
assert CONFIG_OFFSET + CONFIG_SNAPSHOT_SIZE == HEADER_SIZE
HEADER_OFFSETS: Dict[str, int] = _offsets([(n, c) for n, c in HEADER_SPEC if n != "_pad"])
CONFIG_OFFSETS: Dict[str, int] = _offsets([(n, c) for n, c, _ in CONFIG_SPEC])
CONFIG_FORMATS: Dict[str, str] = {n: f for n, _, f in CONFIG_SPEC if f}
CONFIG_UNITS: Dict[str, str] = {
    "inner_kp": "rad/s per deg", "inner_kd": "rad/s per deg/s", "pos_gate_err": "deg",
    "stored_trim": "deg", "sp_offset_max": "deg", "ramp_sp_offset_max": "deg", "sp_offset_rate": "deg/s",
    "base_sp_fwd": "deg", "base_sp_tip": "deg", "base_sp_center": "deg", "base_sp_rate_max": "deg/s",
    "max_drive_speed": "rad/s", "arm_return_speed": "rad/s", "capture_settle_ms": "ms",
    "arm_hold_max_ms": "ms", "log_duration_ms": "ms", "balance_loop_hz": "Hz", "control_loop_hz": "Hz",
    "arm_tau_in": "s", "arm_tau_out": "s", "yaw_sync_max": "rad/s", "speed_current_limit": "A",
}

# Metadata keys that describe the file/transport rather than the controller.
HEADER_METADATA_KEYS = frozenset({
    "telemetry_schema", "telemetry_features", "sample_size_bytes", "sample_count", "checksum",
    "checksum_valid", "build_date", "build_time", "run_start_uptime_ms", "run_end_uptime_ms",
    "run_duration_ms", "end_reason", "test_note", "transport_checksum", "transport_fnv1a",
    "legacy_file",
})
PROFILE_PREFIXES = ("prof_", "profile_", "stall_")


def sample_size(schema: int) -> int:
    """Sample size in bytes for a binary schema (2 -> 220, 3 -> 236, 4-14 -> 240)."""
    if schema == 2:
        return SAMPLE_SIZE_V2
    if schema == 3:
        return SAMPLE_SIZE_V3
    if 4 <= schema <= CURRENT_SCHEMA:
        return SAMPLE_SIZE_V4
    raise ValueError(f"unsupported telemetry schema {schema}; supported binary schemas are 2-{CURRENT_SCHEMA}")


def present_fields(schema: Optional[int], features: Optional[int]) -> Tuple[str, ...]:
    """Canonical sample fields a binary log of this schema/feature set records.

    Mirrors dumpLog: imu_age_ms needs feature bit 0, pilot fields need schema >= 3
    and bit 6, pilot_arm needs schema >= 4 and bit 8.  ``features=None`` means
    "assume everything the layout can carry" (live streams).
    """
    schema = CURRENT_SCHEMA if schema is None else schema
    names = list(SAMPLE_FIELDS)
    pilot = ("pilot_forward", "pilot_steering", "pilot_turn", "pilot_flags")
    if schema < 3 or (features is not None and not features & 64):
        names = [n for n in names if n not in pilot]
    if schema < 4 or (features is not None and not features & 256):
        names = [n for n in names if n != "pilot_arm"]
    if features is not None and not features & 1:
        names = [n for n in names if n != "imu_age_ms"]
    return tuple(names)


def decode_sample(buf: bytes, schema: int = CURRENT_SCHEMA, features: Optional[int] = None) -> Dict[str, Any]:
    """Decode one raw ``BalanceSample`` record into a dict keyed by canonical name.

    ``buf`` must be exactly 220 (schema 2), 236 (schema 3) or 240 (schema 4-14)
    bytes.  Floats are the exact float32 values as Python floats.  Fields the
    record (or its feature bits) does not carry are returned as ``None``; with
    ``features=None`` every field present in the layout is decoded.
    """
    from .model import TelemetryError
    try:
        expected = sample_size(schema)
    except ValueError as exc:
        raise TelemetryError(str(exc)) from None
    if len(buf) != expected:
        raise TelemetryError(f"schema {schema} samples are {expected} bytes, got {len(buf)}; "
                             "pass the schema that wrote the record")
    layout = {SAMPLE_SIZE_V2: SAMPLE_STRUCT_V2, SAMPLE_SIZE_V3: SAMPLE_STRUCT_V3}.get(expected, SAMPLE_STRUCT)
    values = layout.unpack(buf)
    out: Dict[str, Any] = dict.fromkeys(SAMPLE_FIELDS)
    out.update(zip(SAMPLE_FIELDS, values))
    keep = set(present_fields(schema, features))
    for name in SAMPLE_FIELDS:
        if name not in keep:
            out[name] = None
    return out


def encode_sample(sample: Dict[str, Any], schema: int = CURRENT_SCHEMA) -> bytes:
    """Pack a sample dict into raw ``BalanceSample`` bytes (missing/None -> 0)."""
    size = sample_size(schema)
    layout = {SAMPLE_SIZE_V2: SAMPLE_STRUCT_V2, SAMPLE_SIZE_V3: SAMPLE_STRUCT_V3}.get(size, SAMPLE_STRUCT)
    count = len(layout.unpack(bytes(size)))
    values = []
    for name in SAMPLE_FIELDS[:count]:
        value = sample.get(name)
        if value is None:
            value = 0
        values.append(int(value) if name in INT_FIELDS else float(value))
    return layout.pack(*values)


def f32(value: float) -> float:
    """Round a Python float to the nearest float32 value."""
    return struct.unpack("<f", struct.pack("<f", value))[0]


# ---------------------------------------------------------------------------
# Historical (pre-binary) CSV layouts
# ---------------------------------------------------------------------------
@dataclass(frozen=True)
class LegacyColumn:
    name: str                 # name written as legacy_<name>
    description: str
    unit: str = "unknown"
    layouts: Tuple[str, ...] = ()
    reason: str = ""


# Columns that map onto canonical fields in every pre-binary layout.  Each is
# proven by the logSample() source of the commits listed in LEGACY_LAYOUTS.
_COMMON_MAP = {n: n for n in ("t_ms", "state", "roll", "roll_rate", "setpoint", "angle_err", "motor_vel",
                              "bl_pos", "br_pos", "bl_vel", "br_vel", "arm_l", "arm_r",
                              "meas_drift", "meas_vel", "arm_l_tgt", "arm_r_tgt", "sp_offset", "target_vel")}


@dataclass(frozen=True)
class LegacyLayout:
    layout_id: str
    columns: Tuple[str, ...]
    firmware: str             # commit(s) whose source writes this exact header, or "uncommitted"
    description: str
    mapping: Dict[str, str] = field(default_factory=dict)  # historical -> canonical or legacy_*

    def map(self, name: str) -> str:
        return self.mapping.get(name, "legacy_" + name)


def _layout(layout_id: str, header: str, firmware: str, description: str, flags_canonical: bool = False) -> LegacyLayout:
    cols = tuple(header.split(","))
    mapping = {c: _COMMON_MAP.get(c, "legacy_" + c) for c in cols}
    if flags_canonical and "flags" in cols:
        mapping["flags"] = "flags"
    return LegacyLayout(layout_id, cols, firmware, description, mapping)


LEGACY_LAYOUTS: Dict[str, LegacyLayout] = {lay.layout_id: lay for lay in (
    _layout("apr08", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,integral,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r",
            "0ee53ed (2026-04-08)", "First 14-column text log (CSP position mode)."),
    _layout("apr09a", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,integral,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r,meas_drift,meas_vel,pos_shift,flags",
            "640e491 (2026-04-09)", "Adds odometry drift, position shift and April status flags."),
    _layout("apr09b", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,vel_integ,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r,meas_drift,meas_vel,pos_shift,flags",
            "cc3c8f8..a869685 (2026-04-09..11)", "Velocity integrator replaces the cumulative-error integral."),
    _layout("apr11a", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,vel_offset,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r,meas_drift,meas_vel,pos_shift,pos_gate,flags",
            "uncommitted (2026-04-11 experiment)", "Velocity-offset experiment; firmware source not in Git."),
    _layout("apr11b", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,origin_drift,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r,meas_drift,meas_vel,pos_shift,pos_gate,flags",
            "uncommitted (2026-04-11 experiment)", "Leaky-origin experiment; firmware source not in Git."),
    _layout("apr12a", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,arm_bal_frac,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r,meas_drift,meas_vel,pos_shift,flags",
            "0acba21 (2026-04-12)", "First arm balance-assist layout."),
    _layout("apr12b", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,arm_bal_frac,arm_sp_frac,arm_bal_integ,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r,arm_l_tgt,arm_r_tgt,meas_drift,meas_vel,flags",
            "b9395a5 (2026-04-12)", "Arm assist with arm setpoint fraction and integral."),
    _layout("apr12c", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,arm_bal_frac,vel_trim,arm_bal_integ,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r,arm_l_tgt,arm_r_tgt,meas_drift,meas_vel,flags",
            "21f644d (2026-04-12)", "Arm assist plus velocity trim."),
    _layout("apr12d", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,arm_bal_frac,vel_trim,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r,arm_l_tgt,arm_r_tgt,meas_drift,meas_vel,flags",
            "3c4b1bb (2026-04-12)", "CSP-era closing layout."),
    _layout("jul02", "t_ms,state,roll,roll_rate,setpoint,angle_err,motor_vel,sp_offset,target_vel,bl_pos,br_pos,bl_vel,br_vel,arm_l,arm_r,arm_l_tgt,arm_r_tgt,meas_drift,meas_vel,flags",
            "9f579c8..2ffed40 (2026-07-02..03)", "Speed-mode rebuild text log; also the pre-binary /bal_log.csv exported as telemetry_schema=1.",
            flags_canonical=True),
)}
LEGACY_LAYOUT_BY_HEADER: Dict[Tuple[str, ...], LegacyLayout] = {lay.columns: lay for lay in LEGACY_LAYOUTS.values()}

LEGACY_COLUMNS: Dict[str, LegacyColumn] = {c.name: c for c in (
    LegacyColumn("integral", "Cumulative angle-error integral (_cumulative_error).", "deg*s", ("apr08", "apr09a"),
                 "No canonical equivalent."),
    LegacyColumn("vel_integ", "April velocity integrator output (logged from _setpoint).", "deg", ("apr09b",),
                 "Different controller structure from vel_integral; not certainly identical."),
    LegacyColumn("vel_offset", "Velocity-offset experiment term.", "unknown", ("apr11a",), "Firmware source not in Git."),
    LegacyColumn("origin_drift", "Leaky-origin experiment drift term.", "unknown", ("apr11b",), "Firmware source not in Git."),
    LegacyColumn("pos_shift", "April position-loop setpoint shift (_pos_setpoint_shift).", "deg",
                 ("apr09a", "apr09b", "apr11a", "apr11b", "apr12a"), "No canonical equivalent."),
    LegacyColumn("pos_gate", "Position-loop gate from the 2026-04-11 experiments.", "unknown", ("apr11a", "apr11b"),
                 "Firmware source not in Git; cannot prove it equals today's pos_gate."),
    LegacyColumn("arm_bal_frac", "April arm balance-assist fraction.", "fraction", ("apr12a", "apr12b", "apr12c", "apr12d"),
                 "Predecessor of arm_assist_frac with a different algorithm."),
    LegacyColumn("arm_sp_frac", "April arm-scheduled setpoint fraction.", "fraction", ("apr12b",), "No canonical equivalent."),
    LegacyColumn("arm_bal_integ", "April arm balance-assist integral.", "unknown", ("apr12b", "apr12c"), "No canonical equivalent."),
    LegacyColumn("vel_trim", "April velocity trim term.", "deg", ("apr12c", "apr12d"), "No canonical equivalent."),
    LegacyColumn("flags", "April status bits: 0x01 stuck, 0x02/0x04/0x08 safety timers, then (from apr12) 0x10 capture_stable, "
                 "0x20 arms_returning, 0x40 ramp_complete, 0x80 arm_correcting.", "bitfield",
                 ("apr09a", "apr09b", "apr11a", "apr11b", "apr12a", "apr12b", "apr12c", "apr12d"),
                 "Bits 0x01 and 0x80 mean something different from today's flags."),
)}


def legacy_layout_for(columns: Tuple[str, ...]) -> Optional[LegacyLayout]:
    """Return the historical layout whose header is exactly ``columns``."""
    return LEGACY_LAYOUT_BY_HEADER.get(tuple(columns))


def is_canonical_header(columns: Tuple[str, ...]) -> bool:
    """True when every column is a current export name (binary-era device CSV)."""
    return bool(columns) and columns[0] == "t_ms" and all(c in FIELDS for c in columns)


def field_dictionary() -> Dict[str, Any]:
    """JSON-ready dictionary of every canonical and legacy field (documentation)."""
    return {
        "canonical": [FIELDS[name].as_dict() for name in CSV_COLUMNS],
        "legacy": [
            {"name": "legacy_" + c.name, "historical_name": c.name, "unit": c.unit,
             "description": c.description, "layouts": list(c.layouts), "why_not_mapped": c.reason}
            for c in LEGACY_COLUMNS.values()
        ],
        "legacy_layouts": [
            {"layout_id": lay.layout_id, "firmware": lay.firmware, "description": lay.description,
             "columns": list(lay.columns), "mapping": dict(lay.mapping)}
            for lay in LEGACY_LAYOUTS.values()
        ],
    }


def column_unit(name: str) -> str:
    if name in FIELDS:
        return FIELDS[name].unit
    if name.startswith("legacy_") and name[7:] in LEGACY_COLUMNS:
        return LEGACY_COLUMNS[name[7:]].unit
    return "unknown"
