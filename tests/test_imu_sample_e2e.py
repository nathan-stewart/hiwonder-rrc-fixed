"""Exercise QMI register bytes through firmware C wire encoding and host decode."""
import math
import pathlib
import subprocess
import tempfile
import unittest

ROOT = pathlib.Path(__file__).resolve().parents[2]
FIRMWARE = ROOT / "rrc_fixed"
HOST_PACKAGE = ROOT / "ros2_ws/src/tank_rrc"

import sys
sys.path.insert(0, str(HOST_PACKAGE))
from tank_rrc.protocol import Packet, PACKET_FUNC_IMU, decode_rrc_imu


class TestQmi8658FirmwareHostEndToEnd(unittest.TestCase):
    def test_register_burst_firmware_wire_host_si(self):
        with tempfile.TemporaryDirectory(prefix="rrc-imu-e2e-") as tmp:
            executable = pathlib.Path(tmp) / "imu_sample_e2e"
            subprocess.run([
                "cc", "-std=c11", "-Wall", "-Wextra", "-Werror",
                "-I", str(FIRMWARE / "Hiwonder/Peripherals"),
                "-I", str(FIRMWARE / "Hiwonder/Portings"),
                str(FIRMWARE / "tests/test_imu_sample_e2e.c"),
                str(FIRMWARE / "Hiwonder/Peripherals/qmi8658.c"),
                str(FIRMWARE / "Hiwonder/Portings/imu_sample_protocol.c"),
                "-lm", "-o", str(executable),
            ], check=True, capture_output=True, text=True)
            lines = subprocess.run([str(executable)], check=True,
                                   capture_output=True, text=True).stdout.splitlines()

        self.assertEqual(len(lines), 2)
        samples = [decode_rrc_imu(Packet(PACKET_FUNC_IMU, bytes.fromhex(line)))
                   for line in lines]

        distinct = samples[0]
        self.assertEqual(distinct.sequence, 42)
        self.assertEqual(distinct.sensor_type, 2)
        self.assertEqual(distinct.revision_id, 0x7C)
        self.assertEqual(distinct.raw_accel, (2345, -6789, 12345))
        self.assertEqual(distinct.raw_temperature, -1234)
        self.assertEqual(distinct.raw_gyro, (-2345, 6789, -12345))
        self.assertAlmostEqual(distinct.acceleration_m_s2[0], 2345 * 9.80665 / 16384)
        self.assertAlmostEqual(distinct.angular_velocity_rad_s[1], math.radians(6789 / 128))
        self.assertAlmostEqual(distinct.temperature_c, -1234 / 256)

        hardware = samples[1]
        self.assertEqual(hardware.sequence, 43)
        self.assertEqual(hardware.raw_temperature, 11715)
        self.assertEqual(hardware.raw_accel, (11, 163, 16125))
        self.assertAlmostEqual(math.sqrt(sum(x*x for x in hardware.acceleration_m_s2)) /
                               9.80665, 0.98424, places=4)
        self.assertAlmostEqual(hardware.temperature_c, 45.76171875)


if __name__ == "__main__":
    unittest.main()
