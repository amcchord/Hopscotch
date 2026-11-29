"""scripts/radio_model_controls.py on a synthetic EdgeTX 2.11 model (no real radio data)."""
from __future__ import annotations

import importlib.util
import re
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("radio_model_controls", ROOT / "scripts" / "radio_model_controls.py")
rmc = importlib.util.module_from_spec(spec)
spec.loader.exec_module(rmc)

SOURCES = ["I0", "I1", "I2", "I3", "SE", "SB", "SC", "SF", "SA", "SD", "SG", "SH", "P1", "P2", "SL1", "SL2"]


def mix(dest: int, src: str) -> str:
    return (f" -\n   destCh: {dest}\n   srcRaw: \"{src}\"\n   carryTrim: 0\n   mixWarn: 0\n   mltpx: ADD\n"
            "   delayPrec: 0\n   speedPrec: 0\n   flightModes: 000000000\n   weight: 100\n   offset: 0\n"
            "   swtch: \"NONE\"\n   delayUp: 0\n   delayDown: 0\n   speedUp: 0\n   speedDown: 0\n   name: \"\"\n")


MODEL = ("semver: 2.11.0\nheader: \n   name: \"TEST\"\nextendedLimits: 1\nmixData: \n"
         + "".join(mix(i, s) for i, s in enumerate(SOURCES))
         + "expoData: \n -\n   mode: 3\n   srcRaw: \"Thr\"\n   chn: 2\n"
         "switchWarning: \n   SB:\n      pos: up\n   SC:\n      pos: up\n   SE:\n      pos: up\n   SF:\n      pos: up\n"
         "rssiSource: none\nview: 0\nfunctionSwitchConfig: 2730\nfunctionSwitchGroup: 9557\n"
         "functionSwitchStartConfig: 2730\nfunctionSwitchLogicalState: 32\nfunctionSwitchLedONColor: \n   0:\n      r: 248\n")


class RadioModelControlsTests(unittest.TestCase):
    def test_apply_writes_the_scheme_and_keeps_everything_else(self):
        self.assertEqual(rmc.check(MODEL)[0], "CH3 is not the SW1-SW6 macro mix")
        out = rmc.apply(MODEL)
        self.assertEqual(rmc.check(out), [])
        self.assertEqual(rmc.apply(out), out)                         # idempotent
        dests = [int(d) for d in re.findall(r"^   destCh: (\d+)$", out, re.M)]
        self.assertEqual(dests, sorted(dests))                        # EdgeTX order
        self.assertEqual(dests.count(2), 6)
        self.assertNotIn('srcRaw: "I2"', out)
        for k in range(1, 7):
            self.assertIn(f'srcRaw: "SW{k}"', out)
        # Released buttons sum to -90 %; button k adds 4 * 2^(k-1) %.
        lines = re.findall(r'srcRaw: "SW(\d)".*?weight: (-?\d+)\n   offset: (-?\d+)', out, re.S)
        released = sum(-int(w) + int(o) for _, w, o in lines)
        self.assertEqual(released, -90)
        self.assertEqual([2 * int(w) for _, w, _ in lines], [4, 8, 16, 32, 64, 128])
        # Untouched: other mixes, inputs, start config, LED colors.
        for ch, src in ((8, "SA"), (9, "SD"), (0, "I0"), (15, "SL2")):
            self.assertIn(f"   destCh: {ch}\n   srcRaw: \"{src}\"", out)
        self.assertIn("functionSwitchStartConfig: 2730\n", out)
        self.assertIn("functionSwitchLedONColor: \n   0:\n      r: 248\n", out)
        self.assertIn("expoData: \n -\n   mode: 3\n   srcRaw: \"Thr\"\n", out)
        self.assertIn("functionSwitchConfig: 1365\nfunctionSwitchGroup: 0\n", out)
        self.assertIn("functionSwitchLogicalState: 0\n", out)
        self.assertIn("switchWarning: \n   SA:\n      pos: up\n   SB:\n      pos: up\n   SC:\n      pos: up\n"
                      "   SD:\n      pos: up\n   SE:\n      pos: up\n   SF:\n      pos: up\nrssiSource", out)
        removed = set(MODEL.splitlines()) - set(out.splitlines())
        self.assertEqual(removed, {'   srcRaw: "I2"', "functionSwitchConfig: 2730", "functionSwitchGroup: 9557",
                                   "functionSwitchLogicalState: 32"})

    def test_crlf_files_keep_their_line_endings(self):
        raw = MODEL.replace("\n", "\r\n").encode()
        out = rmc.apply_bytes(raw)
        self.assertEqual(out.count(b"\n"), out.count(b"\r\n"))
        self.assertEqual(out.decode().replace("\r\n", "\n"), rmc.apply(MODEL))
        self.assertEqual(rmc.apply_bytes(MODEL.encode()), rmc.apply(MODEL).encode())

    def test_refuses_unexpected_layouts(self):
        with self.assertRaises(ValueError):
            rmc.apply(MODEL.replace("mixData: \n", "mixes: \n"))
        with self.assertRaises(ValueError):
            rmc.apply(MODEL.replace("   destCh: 1\n", "   destCh: 7\n", 1))  # out of order


if __name__ == "__main__":
    unittest.main()
