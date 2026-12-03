import importlib.util
import contextlib
import io
import pathlib
import subprocess
import tempfile
import unittest

spec = importlib.util.spec_from_file_location("servo_diag", pathlib.Path(__file__).with_name("servo_diag.py"))
diag = importlib.util.module_from_spec(spec)
spec.loader.exec_module(diag)


class FragmentedPort:
    def __init__(self, data, chunk_limit=11):
        self.data = bytearray(data)
        self.chunk_limit = chunk_limit

    @property
    def in_waiting(self):
        return min(len(self.data), self.chunk_limit)

    def read(self, count):
        count = min(count, self.chunk_limit, len(self.data))
        value = bytes(self.data[:count])
        del self.data[:count]
        return value


class ServoDiagnosticTests(unittest.TestCase):
    def test_crc8_matches_rtc_packet_crc(self):
        self.assertEqual(diag.crc8(b"123456789"), 0xA1)

    def test_bus_query_frame(self):
        frame = diag.packet(diag.BUS_SERVO, b"\x05\x01")
        self.assertEqual(frame[:4], b"\xaa\x55\x05\x02")
        self.assertEqual(frame[-1], diag.crc8(frame[2:-1]))

    def test_explicit_move_payload_matches_firmware_alignment(self):
        self.assertEqual(diag.move_payload(7, 512, 1000), b"\x01\x00\xe8\x03\x01\x00\x07\x00\x00\x02")

    def test_move_packet_matches_end_to_end_firmware_fixture(self):
        wire = diag.packet(diag.BUS_SERVO, diag.move_payload(1, 693, 1000))
        self.assertEqual(wire, bytes.fromhex("aa 55 05 0a 01 00 e8 03 01 00 01 00 b5 02 b5"))

    def test_captured_move_ack_matches_tag_at_payload_offset_one(self):
        capture = bytes.fromhex("aa 55 05 05 01 81 01 01 01 88")
        self.assertEqual(diag.crc8(capture[2:-1]), capture[-1])
        frames, crc_rejections, malformed, incomplete = diag.parse_frames(capture)
        self.assertEqual((crc_rejections, malformed, incomplete), (0, 0, False))
        self.assertEqual(frames, [(diag.BUS_SERVO, bytes.fromhex("01 81 01 01 01"))])
        received = diag.receive_packet(
            FragmentedPort(capture), timeout=0.02,
            expected_function=diag.BUS_SERVO, expected_tag=0x81,
            expected_tag_offset=1)
        self.assertEqual(received, (diag.BUS_SERVO, bytes.fromhex("01 81 01 01 01")))

    def test_read_reply_requires_exact_id_command_status_and_length(self):
        self.assertEqual(diag.validate_read_reply(bytes.fromhex("01 0d 00 01"), 1, 0x0D, 1), b"\x01")
        for reply in (
            bytes.fromhex("02 0d 00 01"),
            bytes.fromhex("01 0c 00 01"),
            bytes.fromhex("01 0d 00"),
            bytes.fromhex("01 0d ff 01"),
        ):
            with self.assertRaises(RuntimeError):
                diag.validate_read_reply(reply, 1, 0x0D, 1)

    def test_provisional_operating_envelope_is_600_counts(self):
        self.assertEqual(diag.MAX_POSITION, 600)

    def test_diagnostic_reply_layout(self):
        self.assertEqual(diag.DIAGNOSTIC_FORMAT.size, 95)
        self.assertEqual(len(diag.DIAGNOSTIC_FORMAT.unpack(bytes(95))), 27)

    def test_discovery_uses_broadcast_read_id_command(self):
        frame = diag.packet(diag.BUS_SERVO, bytes((0x12, 0xFE)))
        self.assertEqual(frame[4:6], b"\x12\xfe")

    def test_diagnostic_request_dispatch_bytes(self):
        frame = diag.packet(diag.BUS_SERVO, b"\x0e")
        self.assertEqual(frame[:5], b"\xaa\x55\x05\x01\x0e")
        self.assertEqual(frame[-1], diag.crc8(frame[2:-1]))

    def test_actual_firmware_struct_packet_and_crc_end_to_end(self):
        repo = pathlib.Path(__file__).resolve().parents[1]
        fixture_c = repo / "tests" / "servo_diag_wire_fixture.c"
        with tempfile.TemporaryDirectory(prefix="rrc-servo-diag-") as temp_dir:
            fixture_bin = pathlib.Path(temp_dir) / "servo_diag_wire_fixture"
            subprocess.run([
                "cc", "-std=c11", "-I", str(repo / "Hiwonder/Misc"),
                "-I", str(repo / "Hiwonder/Portings"), str(fixture_c),
                str(repo / "Hiwonder/Misc/checksum.c"), "-o", str(fixture_bin),
            ], check=True, cwd=repo)
            wire = subprocess.run([str(fixture_bin)], check=True, capture_output=True).stdout
        self.assertEqual(len(wire), 101)
        self.assertEqual(wire[3], 96)  # 0x8E subcommand + 95-byte packed snapshot
        frames, crc_rejections, malformed, incomplete = diag.parse_frames(wire)
        self.assertEqual((crc_rejections, malformed, incomplete), (0, 0, False))
        self.assertEqual(len(frames), 1)
        function, payload = frames[0]
        self.assertEqual(function, diag.BUS_SERVO)
        decoded = diag.decode_diagnostic_payload(payload)
        self.assertEqual(decoded[0], 1)       # snapshot version
        self.assertEqual(decoded[10], 4)      # receive-timeout failure stage
        self.assertEqual(decoded[11], 3)      # transmitted byte count
        self.assertEqual(decoded[18][:3], b"\x55\x55\xfe")
        self.assertEqual(decoded[-1], 0x16D)  # UART5 BRR
        port = FragmentedPort(wire, chunk_limit=7)
        output = io.StringIO()
        with contextlib.redirect_stdout(output):
            _, received_payload = diag.receive_packet(
                port, timeout=0.02, expected_function=diag.BUS_SERVO,
                expected_tag=0x8E, raw_log=True)
        self.assertEqual(diag.decode_diagnostic_payload(received_payload), decoded)
        self.assertIn("RX RAW CHUNK", output.getvalue())

    def test_receive_errors_distinguish_empty_and_bad_crc(self):
        with self.assertRaisesRegex(TimeoutError, "no received bytes"):
            diag.receive_packet(FragmentedPort(b""), timeout=0.001, expected_function=diag.BUS_SERVO)
        bad_crc = bytearray(diag.packet(diag.BUS_SERVO, b"\x8e"))
        bad_crc[-1] ^= 0x01
        with self.assertRaisesRegex(TimeoutError, "CRC rejection"):
            diag.receive_packet(FragmentedPort(bad_crc), timeout=0.001, expected_function=diag.BUS_SERVO)

    def test_receive_errors_distinguish_telemetry_malformed_and_unexpected(self):
        telemetry = diag.packet(diag.MOTOR, b"\x88")
        with self.assertRaisesRegex(TimeoutError, "unrelated telemetry only"):
            diag.receive_packet(FragmentedPort(telemetry), timeout=0.001, expected_function=diag.BUS_SERVO)
        with self.assertRaisesRegex(TimeoutError, "malformed frame"):
            diag.receive_packet(FragmentedPort(b"\xaa\x55\x05"), timeout=0.001, expected_function=diag.BUS_SERVO)
        wrong_reply = diag.packet(diag.BUS_SERVO, b"\x01")
        with self.assertRaisesRegex(TimeoutError, "unexpected response"):
            diag.receive_packet(FragmentedPort(wrong_reply), timeout=0.001,
                                expected_function=diag.BUS_SERVO, expected_tag=0x8E)


if __name__ == "__main__":
    unittest.main()
