"""Regression tests for the direct Ethernet command/ACK/telemetry codec."""

import os
import struct
import sys
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from ethernet_protocol import (
    ACK_MAGIC,
    ACK_WIRE_SIZE,
    CMD_IGN,
    CMD_IGN_ARM,
    CMD_SV0_ON,
    PACKET_MAGIC,
    TELEMETRY_MAGIC,
    TELEMETRY_WIRE_SIZE,
    ProtocolError,
    ResponseStreamDecoder,
    crc16_ccitt_false,
    decode_ack,
    decode_command,
    decode_response,
    decode_telemetry,
    encode_command,
)


class EthernetProtocolTests(unittest.TestCase):
    def test_crc_known_vector(self):
        self.assertEqual(crc16_ccitt_false(b"123456789"), 0x29B1)

    def test_command_fixture_matches_nucleo_c_test(self):
        data = encode_command("SV0_ON:1860,1860", token=0x12345678)
        self.assertEqual(
            data.hex(),
            "52434b31785634120b01f401440744070656",
        )
        packet = decode_command(data)
        self.assertIsNotNone(packet)
        self.assertEqual(packet.token, 0x12345678)
        self.assertEqual(packet.cmd, CMD_SV0_ON)
        self.assertEqual(packet.mode, 1)
        self.assertEqual(packet.hold_ms, 500)
        self.assertEqual(packet.servo0_pulse_us, 1860)
        self.assertEqual(packet.servo1_pulse_us, 1860)

    def test_command_modes_and_defaults(self):
        test_ign = decode_command(encode_command("4", token=1))
        self.assertEqual((test_ign.cmd, test_ign.mode, test_ign.hold_ms), (CMD_IGN, 0, 1000))

        arm = decode_command(encode_command("IGN_ARM:5000", token=2))
        self.assertEqual((arm.cmd, arm.mode, arm.hold_ms), (CMD_IGN_ARM, 1, 5000))

        all_off = decode_command(encode_command("ALL_OFF", token=3))
        self.assertEqual((all_off.cmd, all_off.mode, all_off.hold_ms), (19, 1, 500))
        self.assertEqual((all_off.servo0_pulse_us, all_off.servo1_pulse_us), (1800, 1800))

    def test_ping_is_ascii_and_bad_commands_are_rejected(self):
        self.assertEqual(encode_command("PING"), b"PING\n")
        for command in ("", "NOPE", "SV0_ON:499,1800", "SV0_ON:1800", "X" * 64):
            with self.assertRaises(ProtocolError, msg=command):
                encode_command(command)

    def test_corrupt_command_is_rejected(self):
        data = bytearray(encode_command("ALL_OFF", token=9))
        data[10] ^= 1
        self.assertIsNone(decode_command(bytes(data)))
        self.assertIsNone(decode_command(bytes(data[:-1])))

    def test_ack_decode(self):
        body = struct.pack("<IIBB", ACK_MAGIC, 0x12345678, CMD_SV0_ON, 1)
        data = body + struct.pack("<H", crc16_ccitt_false(body))
        self.assertEqual(len(data), ACK_WIRE_SIZE)
        self.assertEqual(decode_ack(data), "ACK 305419896 11 1")
        corrupt = bytearray(data)
        corrupt[-1] ^= 1
        self.assertIsNone(decode_ack(bytes(corrupt)))

    def test_telemetry_decode_and_csv_line_compatibility(self):
        payload = b"pressure,12.5"
        body = struct.pack("<IIIB", TELEMETRY_MAGIC, 42, 1000, len(payload))
        body += payload + bytes(200 - len(payload))
        data = body + struct.pack("<H", crc16_ccitt_false(body))
        self.assertEqual(len(data), TELEMETRY_WIRE_SIZE)
        self.assertEqual(decode_telemetry(data), "TLM 42 1000 pressure,12.5")
        self.assertEqual(decode_response(data), "TLM 42 1000 pressure,12.5")

    def test_pong_decode(self):
        self.assertEqual(decode_response(b"PONG\n"), "PONG")
        self.assertIsNone(decode_response(b"PONG extra"))

    def test_tcp_stream_decoder_handles_fragmented_and_coalesced_frames(self):
        decoder = ResponseStreamDecoder()
        ack_body = struct.pack("<IIBB", ACK_MAGIC, 7, CMD_SV0_ON, 1)
        ack = ack_body + struct.pack("<H", crc16_ccitt_false(ack_body))
        self.assertEqual(decoder.feed(b"PO"), [])
        self.assertEqual(decoder.feed(b"NG\n" + ack[:5]), ["PONG"])
        self.assertEqual(decoder.feed(ack[5:]), ["ACK 7 11 1"])


if __name__ == "__main__":
    unittest.main()
