"""Command line: python -m hoptools.telemetry {decode,summarize,build-dataset,validate-dataset,fields}."""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

from . import bundle as htf
from . import dataset, schema
from .model import TelemetryError

REPO = Path(__file__).resolve().parents[2]


def _decode(args: argparse.Namespace) -> int:
    out = Path(args.output)
    for name in args.files:
        path = Path(name)
        run = htf.load_file(path, display_path=_display(path))
        target = htf.write_bundle(run, out, include_samples=not args.no_samples)
        print(f"{name} -> {target} ({len(run.rows)} samples)")
    return 0


def _display(path: Path) -> str:
    try:
        return path.resolve().relative_to(REPO).as_posix()
    except ValueError:
        return str(path)


def _summarize(args: argparse.Namespace) -> int:
    for name in args.targets:
        path = Path(name)
        if path.is_dir() or path.name == "run.json":
            doc = htf.read_bundle(path)
        else:
            run = htf.load_file(path, display_path=_display(path))
            stem = htf.source_stem(path.name)
            ident = htf.derive_run_id(stem)
            doc = htf.run_document(run, ident["run_id"], date=ident["date"], date_basis=ident["date_basis"],
                                   source_stem_text=stem)
        sys.stdout.write(htf.text_summary(doc, max_events=args.max_events))
    return 0


def _build(args: argparse.Namespace) -> int:
    repo = Path(args.repo).resolve()
    report = dataset.build_dataset(repo, Path(args.out) if args.out else None, full=args.full,
                                   full_dir=Path(args.full_out) if args.full_out else None,
                                   log=print if args.verbose else None)
    print(f"{report['runs']} runs from {report['telemetry_files']} telemetry files "
          f"({report['duplicates_merged']} duplicates merged); {len(report['unparsable'])} unparsable, "
          f"{sum(len(v) for v in report['skipped'].values())} skipped; committed {report['committed_bytes'] / 1e6:.1f} MB; "
          f"full-rate samples {report['full_samples_bytes'] / 1e6:.1f} MB" + (" (written)" if args.full else ""))
    for item in report["unparsable"]:
        print(f"  unparsable: {item['path']}: {item['reason']}")
    return 0


def _validate(args: argparse.Namespace) -> int:
    repo = Path(args.repo).resolve()
    problems = dataset.validate_dataset(repo, Path(args.dataset) if args.dataset else None)
    for problem in problems:
        print(problem)
    print("dataset OK" if not problems else f"{len(problems)} problem(s)")
    return 1 if problems else 0


def _fields(args: argparse.Namespace) -> int:
    print(json.dumps(schema.field_dictionary(), indent=1))
    return 0


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(prog="python -m hoptools.telemetry", description=__doc__)
    sub = parser.add_subparsers(dest="command", required=True)
    p = sub.add_parser("decode", help="decode .bal/.csv/.wire/.serial files into HTF bundles")
    p.add_argument("files", nargs="+")
    p.add_argument("-o", "--output", default="output/telemetry/decoded", help="bundle parent directory")
    p.add_argument("--no-samples", action="store_true", help="omit full-rate samples.csv")
    p.set_defaults(func=_decode)
    p = sub.add_parser("summarize", help="print a compact text summary of a file or bundle")
    p.add_argument("targets", nargs="+")
    p.add_argument("--max-events", type=int, default=40)
    p.set_defaults(func=_summarize)
    p = sub.add_parser("build-dataset", help="regenerate telemetry/ from telemetry_logs/ and evidence/")
    p.add_argument("--repo", default=str(REPO))
    p.add_argument("--out", help="dataset directory (default <repo>/telemetry)")
    p.add_argument("--full", action="store_true", help="also write full-rate bundles")
    p.add_argument("--full-out", help="full-rate bundle parent (default <repo>/output/telemetry)")
    p.add_argument("-v", "--verbose", action="store_true")
    p.set_defaults(func=_build)
    p = sub.add_parser("validate-dataset", help="check telemetry/ is byte-identical to a fresh build")
    p.add_argument("--repo", default=str(REPO))
    p.add_argument("--dataset", help="dataset directory (default <repo>/telemetry)")
    p.set_defaults(func=_validate)
    p = sub.add_parser("fields", help="print the canonical field dictionary as JSON")
    p.set_defaults(func=_fields)
    args = parser.parse_args(argv)
    try:
        return args.func(args)
    except TelemetryError as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
