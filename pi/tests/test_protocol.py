"""帧协议自测：python -m unittest discover -s tests -t ."""

from __future__ import annotations

import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from communication import protocol as P  # noqa: E402


class TestCrc(unittest.TestCase):
    def test_modbus_known_vector(self):
        # 经典 MODBUS 例：01 03 00 00 00 01 → CRC 0x840A（低字节在前 0A 84）
        self.assertEqual(P.crc16_modbus(bytes.fromhex("0103000000 01".replace(" ", ""))), 0x0A84)

    def test_empty(self):
        self.assertEqual(P.crc16_modbus(b""), 0xFFFF)


class TestFrames(unittest.TestCase):
    def test_roundtrip(self):
        payload = P.p_move_distance(-250.0, 80.0)
        raw = P.pack_frame(P.MsgId.MOVE_DISTANCE, 7, payload)
        frames = P.FrameParser().feed(raw)
        self.assertEqual(len(frames), 1)
        f = frames[0]
        self.assertEqual(f.msg_id, P.MsgId.MOVE_DISTANCE)
        self.assertEqual(f.seq, 7)
        dist, spd = f.unpack("<ih")
        self.assertEqual(dist, -250)
        self.assertEqual(spd, 80)

    def test_split_across_reads(self):
        raw = P.pack_frame(P.MsgId.HEARTBEAT, 1)
        parser = P.FrameParser()
        got = []
        for b in raw:
            got += parser.feed(bytes([b]))
        self.assertEqual(len(got), 1)

    def test_noise_before_sof_is_skipped(self):
        raw = P.pack_frame(P.MsgId.QUERY, 2)
        got = P.FrameParser().feed(b"\x00\x11\xAA\xAA" + raw)
        self.assertEqual([f.msg_id for f in got], [P.MsgId.QUERY])

    def test_corrupted_payload_dropped(self):
        raw = bytearray(P.pack_frame(P.MsgId.QUERY, 3))
        raw[6] ^= 0xFF  # 改一个 payload 字节
        parser = P.FrameParser()
        self.assertEqual(parser.feed(bytes(raw)), [])
        self.assertEqual(parser.dropped, 1)

    def test_bad_length_rejected(self):
        body = struct.pack("<BBHH", P.VER, P.MsgId.STATUS, 1, 200)  # LEN=200 > 64
        raw = bytes((0xAA, 0x55)) + body + b"\x00\x00"
        parser = P.FrameParser()
        self.assertEqual(parser.feed(raw), [])
        self.assertGreaterEqual(parser.dropped, 1)

    def test_two_frames_in_one_read(self):
        raw = P.pack_frame(P.MsgId.QUERY, 1) + P.pack_frame(P.MsgId.HEARTBEAT, 2)
        got = P.FrameParser().feed(raw)
        self.assertEqual([f.seq for f in got], [1, 2])

    def test_sync_bytes_inside_frame_are_payload(self):
        payload = b"\x00\xaa\x55\xaa\x10\x00"
        raw = P.pack_frame(P.MsgId.SPEED, 0xAA, payload) + P.pack_frame(P.MsgId.QUERY, 5)
        parser = P.FrameParser()
        got = []
        for byte in raw:
            got.extend(parser.feed(bytes([byte])))
        self.assertEqual([(f.seq, f.payload) for f in got], [(0xAA, payload), (5, b"")])


class TestStatus(unittest.TestCase):
    def test_parse_49_bytes(self):
        blob = struct.pack("<HIHI", 9, 12345, 11400, 0)
        blob += struct.pack("<iii", 150, -220, 90500)
        blob += struct.pack("<hh", 80, -150)
        blob += struct.pack("<HHHH", 100, 200, 300, 400)
        blob += b"\x00" * (P.STATUS_LEN - len(blob))
        st = P.parse_status(blob)
        self.assertEqual(st.seq, 9)
        self.assertEqual(st.battery_mv, 11400)
        self.assertEqual(st.odom_x_mm, 150)
        self.assertAlmostEqual(st.yaw_deg, 90.5)

    def test_wrong_length_raises(self):
        with self.assertRaises(ValueError):
            P.parse_status(b"\x00" * 10)


if __name__ == "__main__":
    unittest.main()
