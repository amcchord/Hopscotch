"""Tests for hoptools.telemetry (HTF v1 decoder library and dataset builder)."""
import hashlib
import json
import re
import shutil
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / "scripts"))

from hoptools.telemetry import (TelemetryError, bundle_from_file, decode_pilot_flags, decode_sample,  # noqa: E402
                                encode_bal, load_file, read_bal, read_csv_log, write_bundle)
from hoptools.telemetry import analysis, bundle, dataset, schema  # noqa: E402
from hoptools.telemetry.balfile import fnv1a32  # noqa: E402

LOGS = ROOT / "telemetry_logs"
SCHEMA13_CSV = LOGS / "bal_20260921T030048Z_standup_repeat_wifi.csv"   # small schema-13 export (321 rows)
SCHEMA13_WIRE = LOGS / "bal_20260921T030048Z_standup_repeat_wifi.wire"
APRIL_CSV = LOGS / "bal_20260409_221845.csv"                            # apr09b legacy layout
FAILED_SERIAL = LOGS / "bal_20260913_225425_rs05-startup-fix-assisted.failed.serial"
NOT_TELEMETRY = ROOT / "evidence" / "fast-tip-up" / "trajectory.csv"


def sample(**overrides):
    """A sample whose every field has a distinct, float32-exact value."""
    out = {}
    for index, name in enumerate(schema.SAMPLE_FIELDS):
        if name in schema.INT_FIELDS:
            out[name] = index + 1
        else:
            out[name] = (index + 1) * 0.5 - 7.25
    out["state"] = 2
    out.update(overrides)
    return out


class SampleLayoutTests(unittest.TestCase):
    def test_layout_sizes_and_offsets(self):
        self.assertEqual(schema.SAMPLE_SIZE_V4, 240)
        self.assertEqual(schema.SAMPLE_STRUCT.size, 240)
        self.assertEqual(schema.SAMPLE_OFFSETS["roll"], 24)
        self.assertEqual(schema.SAMPLE_OFFSETS["pilot_forward"], 220)
        self.assertEqual(schema.SAMPLE_OFFSETS["pilot_flags"], 232)
        self.assertEqual(schema.SAMPLE_OFFSETS["pilot_arm"], 236)
        self.assertEqual(schema.HEADER_SIZE, 388)
        self.assertEqual(schema.HEADER_OFFSETS["end_reason"], 113)
        self.assertEqual(schema.CONFIG_OFFSET, 164)
        self.assertEqual(list(schema.SAMPLE_FIELDS[:3]), ["t_ms", "sample_dt_ms", "inner_dt_max_us"])
        self.assertEqual(schema.SAMPLE_FIELDS[-1], "pilot_arm")

    def test_decode_220_236_240(self):
        full = sample(t_ms=123456, pilot_flags=2632, imu_age_ms=9)
        for version, size in ((2, 220), (3, 236), (13, 240)):
            raw = schema.encode_sample(full, version)
            self.assertEqual(len(raw), size)
            decoded = decode_sample(raw, version)
            self.assertEqual(decoded["t_ms"], 123456)
            self.assertEqual(decoded["roll"], full["roll"])
            self.assertEqual(decoded["total_current"], full["total_current"])
            self.assertEqual(decoded["imu_age_ms"], 9)
            self.assertEqual(decoded["pilot_flags"] is None, version < 3)
            self.assertEqual(decoded["pilot_arm"] is None, version < 4)
            self.assertEqual(set(decoded), set(schema.SAMPLE_FIELDS))
        with self.assertRaisesRegex(TelemetryError, "240 bytes, got 220"):
            decode_sample(schema.encode_sample(full, 2))
        with self.assertRaises(TelemetryError):
            decode_sample(bytes(240), schema=schema.CURRENT_SCHEMA + 1)

    def test_feature_bits_mask_fields_like_dumplog(self):
        raw = schema.encode_sample(sample(imu_age_ms=7), 13)
        self.assertIsNone(decode_sample(raw, 13, features=0)["imu_age_ms"])
        self.assertEqual(decode_sample(raw, 13, features=1)["imu_age_ms"], 7)
        masked = decode_sample(raw, 4, features=1 | 64)
        self.assertIsNotNone(masked["pilot_flags"])
        self.assertIsNone(masked["pilot_arm"])  # bit 8 absent
        self.assertIsNotNone(decode_sample(raw, 13, features=65535)["pilot_arm"])

    def test_flag_decoders(self):
        flags = decode_pilot_flags(2120)  # fresh input | lowering active | phase 8
        self.assertTrue(flags["lowering_active"] and flags["fresh_rc_input"])
        self.assertEqual((flags["lower_phase"], flags["lower_phase_name"]), (8, "fault"))
        self.assertEqual(decode_pilot_flags(2632)["lower_phase_name"], "catching")
        self.assertFalse(decode_pilot_flags(None)["known"])
        self.assertEqual(schema.decode_flags(0x50), ["capture_stable", "ramp_complete"])
        self.assertEqual(schema.decode_diag_flags(0x0201), ["inner_saturated", "safety_exit"])
        self.assertEqual(schema.BALANCE_STATES[4], "Lowering")
        self.assertEqual(schema.LOWERING_PHASES[7], "complete")
        names = schema.lowering_phase_names({"lowering_phases": "0:idle 2:reaching 9:loading"})
        self.assertEqual(names[2], "reaching")


class BalFileTests(unittest.TestCase):
    def make(self, count=5, **kwargs):
        rows = [sample(t_ms=20 * i, sample_dt_ms=20 if i else 0) for i in range(count)]
        args = dict(features=65535, start_uptime_ms=5000, end_uptime_ms=5100, build_date="Sep 20 2026",
                    build_time="22:13:23", test_note="unit", end_reason="drive disarmed",
                    config={"inner_kp": 2.25, "sp_curve": [[0.0, 84.0], [1.0, 82.1]], "balance_loop_hz": 200})
        args.update(kwargs)
        return rows, encode_bal(rows, **args)

    def test_round_trip(self):
        rows, data = self.make()
        self.assertEqual(len(data), 388 + 5 * 240)
        self.assertEqual(data[:4], b"BAL2")
        run = read_bal(data, source="unit.bal")
        self.assertEqual(run.schema_version, schema.CURRENT_SCHEMA)
        self.assertEqual(run.features, 65535)
        self.assertEqual(len(run.rows), 5)
        self.assertEqual(run.rows[3]["t_ms"], 60)
        self.assertEqual(run.rows[3]["roll"], rows[3]["roll"])
        self.assertEqual(run.rows[4]["pilot_arm"], rows[4]["pilot_arm"])
        self.assertEqual(run.metadata["checksum_valid"], "1")
        self.assertEqual(run.metadata["checksum"], "0x%08X" % fnv1a32(data[388:]))
        self.assertEqual(run.metadata["end_reason"], "drive disarmed")
        self.assertEqual(run.metadata["test_note"], "unit")
        self.assertEqual(run.metadata["inner_kp"], "2.2500")
        self.assertEqual(run.metadata["sp_curve_1"], "1.00:82.10")
        self.assertEqual(run.metadata["run_duration_ms"], "100")
        self.assertEqual(run.config["balance_loop_hz"], 200)
        self.assertEqual(run.provenance["checks"]["device_checksum"], "verified")
        for version, size in ((2, 220), (3, 236), (4, 240)):
            old = read_bal(encode_bal(rows, schema_version=version, features=511))
            self.assertEqual(old.metadata["sample_size_bytes"], str(size))
            self.assertEqual(old.rows[1]["pilot_arm"] is None, version < 4)
            self.assertEqual(old.rows[1]["pilot_flags"] is None, version < 3)

    def test_integrity_failures(self):
        _, data = self.make()
        corrupt = bytearray(data)
        corrupt[388 + 30] ^= 1
        with self.assertRaisesRegex(TelemetryError, "checksum mismatch"):
            read_bal(bytes(corrupt))
        relaxed = read_bal(bytes(corrupt), strict=False)
        self.assertTrue(any("checksum mismatch" in w for w in relaxed.warnings))
        self.assertEqual(relaxed.metadata["checksum_valid"], "0")
        with self.assertRaisesRegex(TelemetryError, "magic"):
            read_bal(b"XXXX" + data[4:])
        with self.assertRaisesRegex(TelemetryError, "truncated"):
            read_bal(data[:-10])
        with self.assertRaisesRegex(TelemetryError, "trailing"):
            read_bal(data + b"\0")
        with self.assertRaisesRegex(TelemetryError, "header_size"):
            read_bal(self.make(header_size=400)[1])
        with self.assertRaisesRegex(TelemetryError, "240-byte samples"):
            read_bal(self.make(sample_size=236)[1])
        with self.assertRaisesRegex(TelemetryError, "unsupported telemetry schema"):
            read_bal(self.make(count=0, schema_version=99)[1])
        with self.assertRaisesRegex(TelemetryError, "header alone"):
            read_bal(data[:100])

    def test_csv_export_and_bal_agree_at_export_precision(self):
        csv_run = read_csv_log(SCHEMA13_CSV)
        bal_run = read_bal(encode_bal(csv_run.rows, features=csv_run.features))
        self.assertEqual(bal_run.canonical_rows_text(), csv_run.canonical_rows_text())
        self.assertEqual(bundle.dedupe_key(bal_run), bundle.dedupe_key(csv_run))


class CsvLogTests(unittest.TestCase):
    def test_schema13_export(self):
        run = read_csv_log(SCHEMA13_CSV)
        self.assertEqual(run.schema_version, 13)
        self.assertEqual(run.features, 65535)
        self.assertEqual(len(run.rows), 321)
        self.assertEqual(run.provenance["layout"], "device_export")
        self.assertEqual(run.provenance["source_format"], "device_export_clean")
        self.assertEqual(run.provenance["checks"]["transport_checksum"], "not_verifiable_cleaned_export")
        self.assertEqual(run.end_reason, "bailout_angle_error")
        self.assertEqual(run.columns[:len(schema.CSV_COLUMNS)], list(schema.CSV_COLUMNS))
        self.assertEqual(run.source_columns, list(schema.CSV_COLUMNS))
        self.assertIsInstance(run.rows[0]["state"], int)
        self.assertIsInstance(run.rows[0]["roll"], float)
        self.assertEqual(run.config["sp_curve"][0], [0.0, 84.0])
        self.assertEqual(run.config["inner_kp"], 2.0)

    def test_wire_and_csv_are_identical(self):
        wire = read_csv_log(SCHEMA13_WIRE)
        clean = read_csv_log(str(SCHEMA13_CSV))
        self.assertEqual(wire.provenance["checks"]["transport_checksum"], "verified")
        self.assertEqual(wire.provenance["source_format"], "device_export_raw")
        self.assertEqual(wire.provenance["sources"][0]["transport"], "wifi")
        self.assertEqual(wire.rows, clean.rows)
        self.assertEqual(wire.samples_csv(), clean.samples_csv())
        # The existing cleaner produces exactly the committed .csv from the .wire.
        from validate_telemetry import validate
        cleaned, count = validate(SCHEMA13_WIRE.read_bytes())
        self.assertEqual(count, 321)
        self.assertEqual(read_csv_log(cleaned).rows, wire.rows)

    def test_transport_integrity(self):
        raw = SCHEMA13_WIRE.read_bytes()
        lines = raw.split(b"\n")
        row = next(i for i, line in enumerate(lines) if line[:1].isdigit())
        tampered = lines[:]
        tampered[row] = tampered[row].replace(b",", b",9", 1)
        with self.assertRaisesRegex(TelemetryError, "transport checksum mismatch"):
            read_csv_log(b"\n".join(tampered))
        with self.assertRaisesRegex(TelemetryError, "End of log"):
            read_csv_log(raw.split(b"[Balance] --- End of log ---")[0])
        clean = SCHEMA13_CSV.read_bytes().rstrip(b"\n").rsplit(b"\n", 1)[0] + b"\n"
        with self.assertRaisesRegex(TelemetryError, "truncated"):
            read_csv_log(clean)
        with self.assertRaisesRegex(TelemetryError, "incomplete transfer"):
            read_csv_log(FAILED_SERIAL)
        cut = raw.split(b"t_ms,")[0] + b"t_ms,sample_dt_ms,inn[609824][W] write failed\n" + b"[Balance] --- End of log ---\n"
        with self.assertRaisesRegex(TelemetryError, "interrupted"):
            read_csv_log(cut)
        with self.assertRaisesRegex(TelemetryError, "not a balance telemetry log"):
            read_csv_log(NOT_TELEMETRY)

    def test_april_legacy_layout(self):
        run = read_csv_log(APRIL_CSV)
        self.assertEqual(run.provenance["layout"], "apr09b")
        self.assertEqual(run.provenance["source_format"], "legacy_text_log")
        self.assertIsNone(run.schema_version)
        self.assertEqual(len(run.rows), 583)
        self.assertEqual(run.column_map["vel_integ"], "legacy_vel_integ")
        self.assertEqual(run.column_map["flags"], "legacy_flags")
        self.assertEqual(run.column_map["roll"], "roll")
        self.assertIn("legacy_pos_shift", run.columns)
        self.assertTrue(run.has("roll") and run.has("meas_drift"))
        self.assertFalse(run.has("flags") or run.has("bl_torque"))
        header = run.samples_csv().split("\n", 1)[0].split(",")
        self.assertEqual(header[:len(schema.CSV_COLUMNS)], list(schema.CSV_COLUMNS))
        self.assertEqual(header[len(schema.CSV_COLUMNS):], ["legacy_vel_integ", "legacy_pos_shift", "legacy_flags"])
        self.assertEqual(run.metadata, {})  # this early dump carried no '# key=value' lines
        self.assertTrue(any("RAM sample counter" in w for w in read_csv_log(LOGS / "bal_20260410_200622.csv").warnings))


class MappingTests(unittest.TestCase):
    def test_csv_columns_match_firmware_export(self):
        source = (ROOT / "src" / "balance_controller.cpp").read_text()
        body = source[source.index("void BalanceController::dumpLog"):]
        literal = re.search(r'out\.println\(("t_ms,.*?")\);', body, re.S).group(1)
        header = "".join(re.findall(r'"([^"]*)"', literal))  # join adjacent C string literals
        self.assertEqual(tuple(header.split(",")), schema.CSV_COLUMNS)
        loop = body[body.index("for (uint32_t i = 0; i < header.sample_count"):body.index("out.println();")]
        formats = [f for f in re.findall(r'out\.printf\("([^"]*)"', loop) if f.strip(",")]
        tokens = [t for t in ",".join(formats).split(",") if t]
        self.assertEqual(tokens, [schema.FIELDS[c].csv_format for c in schema.CSV_COLUMNS])

    def test_legacy_mappings_are_documented(self):
        for layout in schema.LEGACY_LAYOUTS.values():
            self.assertEqual(layout.columns[0], "t_ms")
            for source, target in layout.mapping.items():
                if target.startswith("legacy_"):
                    self.assertIn(target[len("legacy_"):], schema.LEGACY_COLUMNS, layout.layout_id)
                else:
                    self.assertIn(target, schema.FIELDS)
                    self.assertEqual(source, target)
        self.assertEqual(schema.LEGACY_LAYOUTS["jul02"].map("flags"), "flags")
        self.assertEqual(schema.LEGACY_LAYOUTS["apr12d"].map("flags"), "legacy_flags")
        self.assertEqual(schema.LEGACY_LAYOUTS["apr11a"].map("pos_gate"), "legacy_pos_gate")
        doc = schema.field_dictionary()
        self.assertEqual(len(doc["canonical"]), len(schema.CSV_COLUMNS))
        self.assertTrue(all(f["unit"] and f["description"] and f["provided_by"] for f in doc["canonical"]))

    def test_format_document_lists_every_field(self):
        text = (ROOT / "docs" / "TELEMETRY_FORMAT.md").read_text()
        for name in schema.CSV_COLUMNS:
            self.assertIn(f"| `{name}` |", text)
        for layout in schema.LEGACY_LAYOUTS:
            self.assertIn(f"| `{layout}` |", text)
        for name in schema.LEGACY_COLUMNS:
            self.assertIn(f"| `legacy_{name}` |", text)

    def test_run_ids(self):
        self.assertEqual(bundle.derive_run_id("bal_20260921T030552Z_slow_comparison_wifi")["run_id"],
                         "2026-09-21T030552Z_slow_comparison")
        self.assertEqual(bundle.derive_run_id("bal_20260409_220324")["run_id"], "2026-04-09T220324")
        self.assertEqual(bundle.derive_run_id("bal_20260919_wifi_v4_slow_stop")["run_id"], "2026-09-19_wifi_v4_slow_stop")
        self.assertEqual(bundle.derive_run_id("latest_run"), {"run_id": "undated_latest_run", "date": None,
                                                             "date_basis": "no date in filename"})


class BundleTests(unittest.TestCase):
    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp())

    def tearDown(self):
        shutil.rmtree(self.tmp)

    def test_write_bundle(self):
        run = load_file(SCHEMA13_WIRE, display_path="telemetry_logs/" + SCHEMA13_WIRE.name)
        path = write_bundle(run, self.tmp)
        self.assertEqual(path.name, "2026-09-21T030048Z_standup_repeat")
        doc = json.loads((path / "run.json").read_text())
        self.assertEqual(doc["format"], "htf-1")
        for key in ("run_id", "provenance", "firmware", "summary", "events", "outcome", "config", "metadata",
                    "columns", "duration_s", "end_reason", "sample_rate_hz"):
            self.assertIn(key, doc)
        self.assertEqual(doc["outcome"]["label"], "fell")
        self.assertIn("outcome_basis", doc["outcome"])
        self.assertEqual(doc["events"][-1]["type"], "log_end")
        self.assertTrue(all("t_ms" in e for e in doc["events"]))
        self.assertEqual(doc["provenance"]["sources"][0]["sha256"], hashlib.sha256(SCHEMA13_WIRE.read_bytes()).hexdigest())
        samples = (path / "samples.csv").read_text()
        self.assertEqual(samples.split("\n", 1)[0], ",".join(schema.CSV_COLUMNS))
        self.assertEqual(samples.count("\n"), 322)
        self.assertEqual(hashlib.sha256(samples.encode()).hexdigest(), doc["provenance"]["samples_csv_sha256"])
        digest = (path / "digest.csv").read_text().splitlines()
        self.assertEqual(digest[0].split(","), list(analysis.DIGEST_COLUMNS))
        self.assertTrue(40 <= len(digest) <= 120)
        summary = bundle.text_summary(bundle.read_bundle(path))
        self.assertIn("Outcome (heuristic): fell", summary)

    def test_bundle_from_any_file(self):
        bal = self.tmp / "unit.bal"
        bal.write_bytes(encode_bal([sample(t_ms=20 * i, state=1 if i < 3 else 2) for i in range(10)],
                                   end_reason="drive disarmed"))
        path = bundle_from_file(bal, self.tmp / "out")
        doc = bundle.read_bundle(path)
        self.assertEqual(doc["provenance"]["source_format"], "bal2")
        self.assertEqual(doc["outcome"]["label"], "stopped_while_balanced")
        self.assertEqual(doc["summary"]["time_in_state"]["TippingUp"]["s"], 0.06)
        # float32 values are written exactly (shortest round-trip text)
        import csv
        rows = list(csv.DictReader((path / "samples.csv").read_text().splitlines()))
        self.assertEqual((rows[1]["roll"], rows[1]["t_ms"], rows[1]["imu_age_ms"]), ("0.25", "20", "14"))
        pi = read_bal(encode_bal([sample(roll=3.14159)]))
        self.assertEqual(pi.samples_csv().splitlines()[1].split(",")[9], "3.14159")
        april = bundle_from_file(APRIL_CSV, self.tmp / "out", include_samples=False)
        self.assertFalse((april / "samples.csv").exists())
        self.assertEqual(bundle.read_bundle(april)["provenance"]["layout"], "apr09b")

    def test_outcome_heuristics(self):
        def outcome(rows, **kwargs):
            run = read_bal(encode_bal(rows, **kwargs))
            return analysis.outcome(run, analysis.summarize(run))

        tipping = [sample(t_ms=20 * i, state=1, angle_err=0.0) for i in range(5)]
        self.assertEqual(outcome(tipping, end_reason="tip-up timeout")["label"], "never_balanced")
        fall = tipping + [sample(t_ms=200 + 20 * i, state=2, angle_err=5.0 * i, flags=0x40) for i in range(10)]
        result = outcome(fall, end_reason="bailout_angle_error")
        self.assertEqual((result["label"], result["confidence"], result["phase"]), ("fell", "high", "after_ramp_complete"))
        calm = tipping + [sample(t_ms=200 + 20 * i, state=2, angle_err=0.5) for i in range(10)]
        self.assertEqual(outcome(calm, end_reason="drive disarmed")["label"], "stopped_while_balanced")
        self.assertEqual(outcome(calm, end_reason="duration_limit")["label"], "balancing_at_log_limit")
        self.assertEqual(outcome(calm, end_reason="lower_complete")["label"], "lowering_complete")
        self.assertEqual(outcome(calm, end_reason="lower_wrong_direction")["label"], "lowering_aborted")
        legacy = read_csv_log(APRIL_CSV)
        self.assertEqual(analysis.outcome(legacy, analysis.summarize(legacy))["label"], "fell")
        self.assertEqual(analysis.outcome(legacy, analysis.summarize(legacy))["confidence"], "medium")


class DatasetTests(unittest.TestCase):
    SOURCES = [
        "telemetry_logs/" + SCHEMA13_CSV.name,
        "telemetry_logs/" + SCHEMA13_WIRE.name,
        "telemetry_logs/" + APRIL_CSV.name,
        "telemetry_logs/" + FAILED_SERIAL.name,
        "evidence/fast-tip-up/trajectory.csv",
    ]

    def test_build_is_deterministic_and_merges_duplicates(self):
        with tempfile.TemporaryDirectory() as tmp:
            outputs = []
            for name in ("a", "b"):
                out = Path(tmp) / name
                report = dataset.build_dataset(ROOT, out, sources=self.SOURCES)
                outputs.append({p.relative_to(out).as_posix(): p.read_bytes() for p in out.rglob("*") if p.is_file()})
            self.assertEqual(outputs[0], outputs[1])
            self.assertEqual(report["runs"], 2)
            self.assertEqual(report["duplicates_merged"], 1)
            self.assertEqual([u["path"] for u in report["unparsable"]], ["telemetry_logs/" + FAILED_SERIAL.name])
            self.assertEqual(sum(len(v) for v in report["skipped"].values()), 1)
            catalog = [json.loads(line) for line in outputs[0]["catalog.jsonl"].decode().splitlines()]
            self.assertEqual(catalog[0]["run_id"], "2026-09-21T030048Z_standup_repeat")
            self.assertEqual(catalog[0]["source_paths"][0], "telemetry_logs/" + SCHEMA13_WIRE.name)
            self.assertEqual(len(catalog[0]["source_paths"]), 2)
            self.assertIn(FAILED_SERIAL.name, outputs[0]["README.md"].decode())
            self.assertNotIn("samples.csv", " ".join(outputs[0]))

    def test_committed_dataset_matches_sources(self):
        root = ROOT / dataset.DEFAULT_DATASET
        if not (root / "catalog.jsonl").exists():
            self.skipTest("telemetry/ dataset not built")
        for line in (root / "sources.jsonl").read_text().splitlines():
            record = json.loads(line)
            data = (ROOT / record["path"]).read_bytes()
            self.assertEqual(hashlib.sha256(data).hexdigest(), record["sha256"], record["path"])
        for line in (root / "catalog.jsonl").read_text().splitlines():
            entry = json.loads(line)
            doc = bundle.read_bundle(root / entry["bundle"])
            self.assertEqual(doc["run_id"], entry["run_id"])
            self.assertTrue((root / entry["bundle"] / "digest.csv").exists())


@unittest.skipUnless(shutil.which("clang++"), "clang++ not available")
class CppLayoutTests(unittest.TestCase):
    def test_offsets_match_compiler(self):
        # The saved-run header, sample and config structs all live in the
        # firmware's shared telemetry header; compile against it directly.
        lines = ['#include "balance_telemetry.h"', "#include <cstddef>", "#include <cstdio>", "int main() {",
                 'printf("sizeof BalanceSample %zu\\n", sizeof(BalanceSample));',
                 'printf("sizeof BalanceLogFileHeader %zu\\n", sizeof(BalanceLogFileHeader));',
                 'printf("sizeof BalanceLogConfigSnapshot %zu\\n", sizeof(BalanceLogConfigSnapshot));']
        for name in schema.SAMPLE_FIELDS:
            lines.append(f'printf("sample {name} %zu\\n", offsetof(BalanceSample, {name}));')
        for name in schema.HEADER_OFFSETS:
            lines.append(f'printf("header {name} %zu\\n", offsetof(BalanceLogFileHeader, {name}));')
        for name in schema.CONFIG_OFFSETS:
            member = "reserved" if name == "config_reserved" else name
            lines.append(f'printf("config {name} %zu\\n", offsetof(BalanceLogConfigSnapshot, {member}));')
        lines.append("return 0; }")
        with tempfile.TemporaryDirectory() as tmp:
            probe = Path(tmp) / "probe.cpp"
            probe.write_text("\n".join(lines) + "\n")
            exe = Path(tmp) / "probe"
            subprocess.run(["clang++", "-std=c++17", "-Isrc", "-Itests/stubs", str(probe), "-o", str(exe)],
                           cwd=ROOT, check=True, capture_output=True)
            output = subprocess.run([str(exe)], check=True, capture_output=True, text=True).stdout
        measured = {tuple(line.split()[:2]): int(line.split()[2]) for line in output.splitlines()}
        self.assertEqual(measured[("sizeof", "BalanceSample")], schema.SAMPLE_SIZE_V4)
        self.assertEqual(measured[("sizeof", "BalanceLogFileHeader")], schema.HEADER_SIZE)
        self.assertEqual(measured[("sizeof", "BalanceLogConfigSnapshot")], schema.CONFIG_SNAPSHOT_SIZE)
        for name, offset in schema.SAMPLE_OFFSETS.items():
            self.assertEqual(measured[("sample", name)], offset, name)
        for name, offset in schema.HEADER_OFFSETS.items():
            self.assertEqual(measured[("header", name)], offset, name)
        for name, offset in schema.CONFIG_OFFSETS.items():
            self.assertEqual(measured[("config", name)], offset, name)


if __name__ == "__main__":
    unittest.main()
