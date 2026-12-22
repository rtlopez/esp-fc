#!/usr/bin/env python3
"""MSP frame tests, run: python3 -m unittest discover -s tools/python -p 'test_*.py'"""

import unittest

from espfc_msp.frame import MSP_TYPE_REPLY, MspParser, build_request, crc8_dvb_s2


def feed_all(parser, data):
    frames = []
    for byte in data:
        frame = parser.feed(byte)
        if frame:
            frames.append(frame)
    return frames


def v2_reply(cmd, payload, flags=0):
    body = bytes((flags, cmd & 0xFF, cmd >> 8, len(payload) & 0xFF, len(payload) >> 8)) + payload
    checksum = 0
    for value in body:
        checksum = crc8_dvb_s2(checksum, value)
    return b"$X>" + body + bytes((checksum,))


class Crc8Test(unittest.TestCase):
    def test_check_value(self):
        crc = 0
        for value in b"123456789":
            crc = crc8_dvb_s2(crc, value)
        self.assertEqual(crc, 0xBC)


class BuildRequestTest(unittest.TestCase):
    def test_v1_without_payload(self):
        request = build_request(101)
        self.assertEqual(request.raw, b"$M<\x00\x65\x65")

    def test_v2_for_16_bit_command(self):
        request = build_request(0x1234)
        self.assertEqual(request.raw[:3], b"$X<")
        self.assertEqual(request.raw[4:6], bytes((0x34, 0x12)))


class MspParserTest(unittest.TestCase):
    def test_v1_reply(self):
        data = b"$M>\x02\x65\x01\x02" + bytes((0x02 ^ 0x65 ^ 0x01 ^ 0x02,))
        frames = feed_all(MspParser(), data)
        self.assertEqual(len(frames), 1)
        frame = frames[0]
        self.assertEqual(frame.direction, MSP_TYPE_REPLY)
        self.assertEqual(frame.cmd, 101)
        self.assertEqual(frame.payload, b"\x01\x02")
        self.assertEqual(frame.raw, data)

    def test_v2_reply(self):
        data = v2_reply(0x1234, b"\xaa\xbb\xcc", flags=1)
        frames = feed_all(MspParser(), data)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].version, 1)
        self.assertEqual(frames[0].cmd, 0x1234)
        self.assertEqual(frames[0].flags, 1)
        self.assertEqual(frames[0].payload, b"\xaa\xbb\xcc")

    def test_garbage_before_frame_is_skipped(self):
        data = b"\x00\x01$junk" + b"$M>\x00\x66\x66"
        frames = feed_all(MspParser(), data)
        self.assertEqual([f.cmd for f in frames], [102])

    def test_bad_checksum_is_dropped_and_parser_recovers(self):
        bad = b"$M>\x01\x65\x07\x00"
        good = b"$M>\x00\x66\x66"
        frames = feed_all(MspParser(), bad + good)
        self.assertEqual([f.cmd for f in frames], [102])

    def test_frame_split_across_chunks(self):
        parser = MspParser()
        data = v2_reply(300, b"\x01\x02\x03")
        self.assertEqual(feed_all(parser, data[:4]), [])
        self.assertEqual(feed_all(parser, data[4:9]), [])
        frames = feed_all(parser, data[9:])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0].payload, b"\x01\x02\x03")

    def test_two_frames_back_to_back(self):
        data = b"$M>\x00\x66\x66" + v2_reply(7, b"\x09")
        frames = feed_all(MspParser(), data)
        self.assertEqual([f.cmd for f in frames], [102, 7])


if __name__ == "__main__":
    unittest.main()
