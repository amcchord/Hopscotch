"""Cross-checks hoptools.link.protocol against the C++ lib/hoplink implementation."""
import json
import shutil
import struct
import subprocess
import sys
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from hoptools.link import protocol as p  # noqa: E402


def native_vectors():
    if not shutil.which("clang++"):
        return None
    out = ROOT / "output"
    out.mkdir(exist_ok=True)
    exe = out / "test_hoplink_native"
    subprocess.run(["clang++", "-std=c++17", "-Wall", "-Wextra", "-Werror", f"-I{ROOT / 'lib/hoplink/src'}",
                    str(ROOT / "tests/test_hoplink_native.cpp"), "-o", str(exe)], check=True)
    run = subprocess.run([str(exe), "--vectors"], check=True, capture_output=True, text=True)
    return {k: bytes.fromhex(v) for k, v in json.loads(run.stdout).items()}


class PurePythonTests(unittest.TestCase):
    def test_checksums(self):
        self.assertEqual(p.crc16(b"123456789"), 0x29B1)
        self.assertEqual(p.crc32(b"123456789"), 0xCBF43926)

    def test_cobs_round_trip_and_canonical_form(self):
        cases = [b"", b"\0", b"\0\0", bytes(range(1, 255)), bytes(range(1, 256)), bytes(range(256)) * 3,
                 bytes(254 * [7])]
        for data in cases:
            enc = p.cobs_encode(data)
            self.assertNotIn(0, enc)
            self.assertEqual(p.cobs_decode(enc), data)
        self.assertEqual(len(p.cobs_encode(bytes(254 * [7]))), 255)
        with self.assertRaises(ValueError):
            p.cobs_decode(b"\x05\x01")

    def test_packet_decoder_resyncs(self):
        frame = p.frame(p.Ping(1, 2), 3).encode()
        good = p.encode_packet(p.CHAN_LINK, frame)
        bad = bytearray(good)
        bad[2] ^= 0x10
        dec = p.PacketDecoder()
        got = list(dec.feed(bytes(bad) + b"\0\0" + good + bytes(3000 * [0x55]) + b"\0" + good))
        self.assertEqual(len(got), 2)
        self.assertEqual(dec.errors, 2)
        self.assertEqual(p.Frame.decode(got[0][1]).message(), p.Ping(1, 2))

    def test_message_sizes_match_header(self):
        for name, size in p.EXPECTED_SIZES.items():
            self.assertEqual(getattr(p, name).struct_size(), size, name)
        self.assertEqual(p.MAX_PAYLOAD, 2 + p.SAMPLE_SIZE)
        self.assertLessEqual(p.Status.struct_size(), p.MAX_PAYLOAD)

    def test_status_round_trip(self):
        s = p.Status(uptime_ms=5, flags=int(p.StatusFlag.DRIVE_ARMED), state_name="IDLE", end_reason="x" * 40)
        s.motors[2]["torque"] = 0.5
        back = p.Status.unpack(s.pack())
        self.assertEqual(back.motors[2]["torque"], 0.5)
        self.assertEqual(back.end_reason, "x" * 23)   # NUL-terminated fixed field
        self.assertTrue(back.has(p.StatusFlag.DRIVE_ARMED))
        roles = [m["role"] for m in back.to_dict()["motors"]]
        # firmware MotorRole order (src/motor_manager.h), not front/back left/right
        self.assertEqual(roles, ["front_right", "back_right", "back_left", "front_left", "arm_left", "arm_right"])

    def test_short_payload_zero_extends(self):
        cfg = p.StreamCfg.unpack(bytes([5, 1]))
        self.assertEqual((cfg.status_hz, cfg.live_samples, cfg.reserved), (5, 1, 0))


@unittest.skipUnless(shutil.which("clang++"), "clang++ unavailable")
class CrossLanguageTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.v = native_vectors()

    def test_decode_cpp_vectors(self):
        v = self.v
        hello = p.Hello.unpack(v["Hello"])
        self.assertEqual((hello.protocol_version, hello.client_kind, hello.client_name), (1, 1, "core2-bridge"))
        self.assertEqual(hello.pack(), v["Hello"])
        rsp = p.HelloRsp.unpack(v["HelloRsp"])
        self.assertEqual(rsp.git_sha, "491df85f41+dirt")
        self.assertEqual(rsp.slot, "app1")
        self.assertEqual(rsp.nonce, bytes(range(0xA0, 0xB0)))
        self.assertEqual(rsp.channel_map, list(range(1, 13)))
        self.assertEqual((rsp.mtu, rsp.authenticated, rsp.rc_source, rsp.uptime_ms), (247, 1, 1, 123456789))
        self.assertEqual(rsp.pack(), v["HelloRsp"])
        res = p.Result.unpack(v["Result"])
        self.assertEqual((res.for_type, res.for_seq, res.code, res.text), (0x24, 200, 4, "not balancing"))
        self.assertEqual(res.pack(), v["Result"])
        st = p.Status.unpack(v["Status"])
        self.assertEqual(st.uptime_ms, 4000000000)
        self.assertEqual((st.rssi, st.lq, st.rc_age_ms, st.balance_state), (-61, 99, 18, 2))
        self.assertAlmostEqual(st.tilt, 89.5)
        self.assertEqual(st.inner_fault, 0x8001)
        self.assertEqual(st.motors[5]["temp_c10"], 320)
        self.assertAlmostEqual(st.motors[5]["pos"], 7.5)
        self.assertEqual(st.channels[15], p.CRSF_MIN + 1500)
        self.assertEqual((st.state_name, st.end_reason), ("BALANCING", "none"))
        self.assertEqual(st.to_dict()["boot_health_name"], "marked_valid")
        self.assertEqual((st.posture_name, st.macro_name), ("balancing", "twirl"))
        self.assertEqual(p.Status.unpack(v["Status"][:241]).posture_name, "off")   # robots before posture
        legacy = p.Status.unpack(v["Status"][:240])        # robots before the field
        self.assertEqual(legacy.boot_health, 0)
        self.assertEqual(st.pack(), v["Status"])
        for name in ("RunEvent", "RcFrame", "RcState", "LogInfo", "LogDone", "OtaBegin", "OtaAck", "OtaResult"):
            msg = getattr(p, name).unpack(v[name])
            self.assertEqual(msg.pack(), v[name], name)
        self.assertEqual(p.RcState.unpack(v["RcState"]).reason, p.RcReason.REVOKED_RADIO_OVERRIDE)
        self.assertEqual(p.LogInfo.unpack(v["LogInfo"]).crc32, 0xDEADBEEF)
        self.assertEqual(p.OtaBegin.unpack(v["OtaBegin"]).sha256, bytes(range(32)))

    def test_packet_and_auth(self):
        self.assertEqual(p.encode_packet(p.CHAN_LINK, bytes([0, 0x11, 0, 0x22])), self.v["packet_link_00110022"])
        self.assertEqual(p.auth_hmac("test-token", bytes(range(0xA0, 0xB0))), self.v["auth_hmac_test-token_nonceA0"])


if __name__ == "__main__":
    unittest.main()
