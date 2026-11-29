"""Hopscotch balance telemetry: one decoder library for every log format.

Public API (a contract for firmware tooling, simulators and agents):

* ``schema``   - canonical field dictionary, binary layouts, ``decode_sample``,
                 ``BALANCE_STATES``, ``LOWERING_PHASES``, flag decoders.
* ``balfile``  - ``read_bal(data) -> Run`` and ``encode_bal(...) -> bytes`` for the
                 raw on-robot ``/bal_log.bin`` (magic "BAL2").
* ``csvlog``   - ``read_csv_log(path_or_text) -> Run`` for device CSV exports
                 (schemas 1-14, raw or cleaned) and every historical CSV layout.
* ``model``    - ``Run`` dataclass and ``TelemetryError``.
* ``bundle``   - ``write_bundle(run, out_dir)``, ``bundle_from_file(path, out_dir)``,
                 ``load_file(path)``: the Hopscotch Telemetry Format (HTF v1).
* ``dataset``  - build/validate the committed ``telemetry/`` dataset.

Command line: ``python -m hoptools.telemetry --help``.  Standard library only.
"""
from .model import Run, TelemetryError
from .schema import (BALANCE_STATES, CSV_COLUMNS, LOWERING_PHASES, SAMPLE_FIELDS, SAMPLE_SIZE_V4,
                     decode_pilot_flags, decode_sample)
from .balfile import encode_bal, read_bal
from .csvlog import read_csv_log
from .bundle import FORMAT, bundle_from_file, load_file, read_bundle, write_bundle

__all__ = [
    "Run", "TelemetryError", "BALANCE_STATES", "CSV_COLUMNS", "LOWERING_PHASES", "SAMPLE_FIELDS",
    "SAMPLE_SIZE_V4", "decode_pilot_flags", "decode_sample", "encode_bal", "read_bal", "read_csv_log",
    "FORMAT", "bundle_from_file", "load_file", "read_bundle", "write_bundle",
]
