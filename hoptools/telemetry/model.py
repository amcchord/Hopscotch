"""In-memory representation of one decoded balance run."""
from __future__ import annotations

import csv
import io
import math
from dataclasses import dataclass, field
from decimal import Decimal
from typing import Any, Dict, Iterable, Iterator, List, Optional

from . import schema


class TelemetryError(ValueError):
    """Raised when telemetry cannot be decoded or fails an integrity check."""


@dataclass
class Run:
    """One balance-telemetry run, independent of the source format.

    ``rows`` hold typed values (int, float or None) keyed by canonical column
    name; ``columns`` lists the canonical columns followed by any
    ``legacy_<name>`` columns kept from historical layouts.  ``provenance``
    records where the run came from (paths, sha256, source format, checks).
    """

    metadata: Dict[str, str] = field(default_factory=dict)     # every '# key=value' (verbatim strings)
    config: Dict[str, Any] = field(default_factory=dict)       # typed controller configuration snapshot
    columns: List[str] = field(default_factory=lambda: list(schema.CSV_COLUMNS))
    rows: List[Dict[str, Any]] = field(default_factory=list)
    provenance: Dict[str, Any] = field(default_factory=dict)
    schema_version: Optional[int] = None      # telemetry schema, None for pre-binary text logs
    features: Optional[int] = None            # header.reserved feature bits, when known
    header: Dict[str, Any] = field(default_factory=dict)       # binary header fields, when known
    source_columns: List[str] = field(default_factory=list)    # header line exactly as recorded
    column_map: Dict[str, str] = field(default_factory=dict)   # source column -> canonical/legacy name
    warnings: List[str] = field(default_factory=list)
    float32: bool = False                     # True when floats are exact float32 values (binary source)

    # -- basic accessors -------------------------------------------------
    def __len__(self) -> int:
        return len(self.rows)

    def column(self, name: str) -> List[Any]:
        """All values of one column (None where unknown)."""
        return [row.get(name) for row in self.rows]

    def has(self, name: str) -> bool:
        """True when at least one row has a value for ``name``."""
        return any(row.get(name) is not None for row in self.rows)

    @property
    def present_columns(self) -> List[str]:
        return [c for c in self.columns if self.has(c)]

    @property
    def legacy_columns(self) -> List[str]:
        return [c for c in self.columns if c.startswith("legacy_")]

    @property
    def end_reason(self) -> Optional[str]:
        value = self.metadata.get("end_reason") or self.header.get("end_reason")
        return None if value in (None, "", "unknown") else value

    @property
    def test_note(self) -> Optional[str]:
        value = self.metadata.get("test_note") or self.header.get("test_note")
        return None if value in (None, "", "none") else value

    @property
    def duration_s(self) -> float:
        times = [t for t in self.column("t_ms") if t is not None]
        return (max(times) - min(times)) / 1000.0 if times else 0.0

    @property
    def sample_rate_hz(self) -> Optional[float]:
        times = [t for t in self.column("t_ms") if t is not None]
        gaps = sorted(b - a for a, b in zip(times, times[1:]) if b > a)
        if not gaps:
            return None
        median = gaps[len(gaps) // 2]
        return round(1000.0 / median, 3) if median else None

    def records(self, names: Optional[Iterable[str]] = None) -> Iterator[Dict[str, Any]]:
        """Iterate rows restricted to ``names`` (default: all columns)."""
        names = list(names or self.columns)
        for row in self.rows:
            yield {n: row.get(n) for n in names}

    def state_name(self, value: Optional[int]) -> str:
        if value is None:
            return ""
        return schema.BALANCE_STATES.get(int(value), f"state_{value}")

    # -- CSV rendering ---------------------------------------------------
    def format_value(self, name: str, value: Any) -> str:
        return format_value(value, float32=self.float32)

    def samples_csv(self) -> str:
        """Full-rate canonical CSV text (header + rows, LF line endings)."""
        out = io.StringIO()
        writer = csv.writer(out, lineterminator="\n")
        writer.writerow(self.columns)
        for row in self.rows:
            writer.writerow([format_value(row.get(c), float32=self.float32) for c in self.columns])
        return out.getvalue()

    def canonical_rows_text(self) -> str:
        """Rows quantized to the firmware export precision (used for deduplication).

        Two sources of the same stored run (e.g. a ``.wire`` capture and its
        cleaned ``.csv``, or a ``.bal`` file and its CSV export) produce the same
        text here even when one carries more float precision than the other.
        """
        lines = []
        names = [c for c in self.columns]
        for row in self.rows:
            cells = []
            for name in names:
                value = row.get(name)
                spec = schema.FIELDS.get(name)
                if value is None:
                    cells.append("")
                elif spec is not None and spec.csv_format and not spec.is_int and isinstance(value, float):
                    cells.append(_printf(spec.csv_format, value))
                else:
                    cells.append(format_value(value))
            lines.append(",".join(cells))
        return ",".join(names) + "\n" + "\n".join(lines) + "\n"


def _printf(fmt: str, value: float) -> str:
    if math.isnan(value):
        return "nan"
    if math.isinf(value):
        return "inf" if value > 0 else "-inf"
    text = fmt % value
    if text.startswith("-") and float(text) == 0.0:
        text = text[1:]  # treat -0.000 and 0.000 as the same quantized value
    return text


def format_value(value: Any, float32: bool = False) -> str:
    """Stable, lossless text for one cell: '' for None, ints in decimal,
    floats as the shortest decimal that round-trips (float32-aware)."""
    if value is None:
        return ""
    if isinstance(value, bool):
        return "1" if value else "0"
    if isinstance(value, int):
        return str(value)
    if isinstance(value, float):
        if math.isnan(value):
            return "nan"
        if math.isinf(value):
            return "inf" if value > 0 else "-inf"
        if float32:
            for digits in range(1, 10):
                text = "%.*g" % (digits, value)
                if schema.f32(float(text)) == value:
                    break
        else:
            text = repr(value)
        if "e" in text or "E" in text:
            text = format(Decimal(text), "f")
        return text
    return str(value)
