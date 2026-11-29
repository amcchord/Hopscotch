#!/usr/bin/env python3
"""Apply (or check) the Hopscotch GX12 control mapping in an EdgeTX 2.11 model YAML.

docs/RADIO_CONTROLS.md defines the scheme; this edits only what it needs:

- CH3 (destCh 2): the six function buttons SW1-SW6 replace the unused
  left-stick throttle input. Line k uses source SWk, weight 2^k % and offset
  2^k % (SW1's offset also carries the -90 % idle level: -88 %), so released
  buttons give -90 % and button k adds 4 * 2^(k-1) %. Decoded by src/macros.h.
- SW1-SW6 become momentary ("toggle") buttons outside any radio group.
- Startup switch warnings for SA and SD in the up (safe: disarmed, lay) position.

Every other line is kept byte-for-byte (SA/SD already feed CH9/CH10). The
model file stays on the radio and in private local backups, never in Git.

usage: scripts/radio_model_controls.py check MODEL.yml
       scripts/radio_model_controls.py apply MODEL.yml OUT.yml
"""
from __future__ import annotations

import argparse
import re
import sys
from pathlib import Path

MACRO_DEST = 2                      # 0-based destCh: physical CH3
BUTTONS = ("JUMP", "FLIP", "TWIRL", "WAVE", "WIGGLE", "PUSHUP")   # mixer line names (6 chars)
FS_TOGGLE_ALL = sum(1 << (2 * i) for i in range(6))   # 2 bits per switch, 1 = toggle (momentary)
WARN_ORDER = ("SA", "SB", "SC", "SD", "SE", "SF", "SG", "SH")
SAFE_WARNINGS = {"SA": "up", "SD": "up"}


def mix_line(button: int) -> str:
    weight = 1 << button
    offset = weight - 90 if button == 1 else weight
    return (" -\n"
            f"   destCh: {MACRO_DEST}\n"
            f"   srcRaw: \"SW{button}\"\n"
            "   carryTrim: 0\n   mixWarn: 0\n   mltpx: ADD\n   delayPrec: 0\n   speedPrec: 0\n"
            "   flightModes: 000000000\n"
            f"   weight: {weight}\n"
            f"   offset: {offset}\n"
            "   swtch: \"NONE\"\n   delayUp: 0\n   delayDown: 0\n   speedUp: 0\n   speedDown: 0\n"
            f"   name: \"{BUTTONS[button - 1]}\"\n")


def _block(text: str, key: str) -> tuple[int, int]:
    """(start, end) character span of a top-level `key:` block, header included."""
    m = re.search(rf"^{re.escape(key)}:[^\n]*\n", text, re.M)
    if not m:
        raise ValueError(f"model has no {key} block")
    end = re.search(r"^\S", text[m.end():], re.M)
    return m.start(), m.end() + (end.start() if end else len(text) - m.end())


def _items(body: str) -> list[str]:
    parts = re.split(r"(?m)^ -\n", body)
    if parts[0].strip():
        raise ValueError("unexpected mixData layout")
    return [" -\n" + p for p in parts[1:]]


def _dest(item: str) -> int:
    m = re.search(r"^   destCh: (\d+)$", item, re.M)
    if not m:
        raise ValueError("mix line without destCh")
    return int(m.group(1))


def _set_scalar(text: str, key: str, value: int) -> str:
    new, n = re.subn(rf"^{key}: \d+$", f"{key}: {value}", text, flags=re.M)
    if n != 1:
        raise ValueError(f"model has no single {key}")
    return new


def apply(text: str) -> str:
    start, end = _block(text, "mixData")
    header_end = text.index("\n", start) + 1
    items = [i for i in _items(text[header_end:end]) if _dest(i) != MACRO_DEST]
    at = sum(1 for i in items if _dest(i) < MACRO_DEST)
    if any(_dest(a) > _dest(b) for a, b in zip(items, items[1:])):
        raise ValueError("mixData is not ordered by destCh")
    items[at:at] = [mix_line(k) for k in range(1, 7)]
    text = text[:header_end] + "".join(items) + text[end:]

    text = _set_scalar(text, "functionSwitchConfig", FS_TOGGLE_ALL)
    text = _set_scalar(text, "functionSwitchGroup", 0)
    text = _set_scalar(text, "functionSwitchLogicalState", 0)

    start, end = _block(text, "switchWarning")
    header_end = text.index("\n", start) + 1
    warnings = dict(re.findall(r"^   (S[A-H]):\n      pos: (\w+)\n", text[header_end:end], re.M))
    if "".join(f"   {k}:\n      pos: {v}\n" for k, v in warnings.items()) != text[header_end:end]:
        raise ValueError("unexpected switchWarning layout")
    warnings.update(SAFE_WARNINGS)
    block = "".join(f"   {k}:\n      pos: {warnings[k]}\n" for k in WARN_ORDER if k in warnings)
    return text[:header_end] + block + text[end:]


def check(text: str) -> list[str]:
    """Differences from the scheme (empty when the model is up to date)."""
    problems = []
    start, end = _block(text, "mixData")
    items = _items(text[text.index("\n", start) + 1:end])
    macro = [i for i in items if _dest(i) == MACRO_DEST]
    if macro != [mix_line(k) for k in range(1, 7)]:
        problems.append("CH3 is not the SW1-SW6 macro mix")
    for key, want in (("functionSwitchConfig", FS_TOGGLE_ALL), ("functionSwitchGroup", 0)):
        m = re.search(rf"^{key}: (\d+)$", text, re.M)
        if not m or int(m.group(1)) != want:
            problems.append(f"{key} is not {want}")
    for sw, pos in SAFE_WARNINGS.items():
        if not re.search(rf"^switchWarning:[^\n]*\n(?:   .*\n|      .*\n)*?   {sw}:\n      pos: {pos}\n", text, re.M):
            problems.append(f"no {sw} {pos} startup warning")
    for ch, sw in ((8, "SA"), (9, "SD")):
        if not any(_dest(i) == ch and f'srcRaw: "{sw}"' in i for i in items):
            problems.append(f"CH{ch + 1} is not {sw}")
    return problems


def apply_bytes(raw: bytes) -> bytes:
    """apply() on file bytes, keeping EdgeTX's CRLF line endings."""
    text = raw.decode("ascii")
    crlf = "\r\n" in text
    new = apply(text.replace("\r\n", "\n"))
    return (new.replace("\n", "\r\n") if crlf else new).encode("ascii")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("check"); c.add_argument("model", type=Path)
    a = sub.add_parser("apply"); a.add_argument("model", type=Path); a.add_argument("out", type=Path)
    args = ap.parse_args()
    raw = args.model.read_bytes()
    text = raw.decode("ascii").replace("\r\n", "\n")
    if args.cmd == "check":
        problems = check(text)
        print("model is up to date" if not problems else "\n".join(problems))
        return 1 if problems else 0
    new = apply_bytes(raw)
    if check(new.decode("ascii").replace("\r\n", "\n")):
        raise SystemExit("apply did not converge")
    if args.out.resolve() == args.model.resolve():
        raise SystemExit("write to a new file; copy it onto the radio after review")
    args.out.write_bytes(new)
    print(f"wrote {args.out} ({len(new)} bytes)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
