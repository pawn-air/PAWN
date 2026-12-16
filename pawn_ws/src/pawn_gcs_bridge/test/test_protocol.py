import math
import struct
import unittest

from pawn_gcs_bridge.protocol import (
    VIDEO_HEADER_FORMAT,
    euler_rpy_to_quaternion,
    parse_video_packet,
    tello_state_to_imu,
    twist_to_rc,
)


class TestProtocol(unittest.TestCase):
    def test_parse_video_packet(self):
        unix_ms = 1734350123456.5
        jpeg = b"\xff\xd8\xff\xe0FAKEJPEG\xff\xd9"
        payload = struct.pack(VIDEO_HEADER_FORMAT, 42, unix_ms) + jpeg

        pkt = parse_video_packet(payload)
        self.assertEqual(pkt.frame_id, 42)
        self.assertAlmostEqual(pkt.unix_ms, unix_ms, places=3)
        self.assertEqual(pkt.jpeg_bytes, jpeg)
        self.assertEqual(pkt.stamp_sec, 1734350123)
        self.assertAlmostEqual(pkt.stamp_nanosec, 456_500_000, delta=2_000)

    def test_parse_video_packet_rejects_short(self):
        with self.assertRaises(ValueError):
            parse_video_packet(b"short")

    def test_euler_identity_quaternion(self):
        qx, qy, qz, qw = euler_rpy_to_quaternion(0.0, 0.0, 0.0)
        self.assertAlmostEqual(qx, 0.0)
        self.assertAlmostEqual(qy, 0.0)
        self.assertAlmostEqual(qz, 0.0)
        self.assertAlmostEqual(qw, 1.0)

    def test_tello_state_to_imu_flu_conversion(self):
        state = {
            "pitch": 0,
            "roll": 0,
            "yaw": 90,
            "agx": 100.0,
            "agy": 200.0,
            "agz": -1000.0,
            "bat": 87,
            "h": 120,
            "tof": 125,
        }
        imu = tello_state_to_imu(state)
        self.assertAlmostEqual(imu.battery_pct, 87.0)
        self.assertAlmostEqual(imu.height_m, 1.2)
        self.assertAlmostEqual(imu.tof_m, 1.25)
        self.assertAlmostEqual(imu.az, 9.80665, places=4)
        self.assertLess(imu.ay, 0.0)
        # 90 deg CW in Tello -> -90 deg CCW in FLU -> qz = sin(-pi/4) < 0
        self.assertAlmostEqual(imu.qz, -math.sqrt(0.5), places=5)
        self.assertAlmostEqual(imu.qw, math.sqrt(0.5), places=5)

    def test_twist_to_rc_signs_and_clamping(self):
        # Forward (+vx), left (+vy), up (+vz), CCW yaw (+wz)
        rc = twist_to_rc(0.6, 0.6, 0.4, 1.0, max_speed_xy=0.6, max_speed_z=0.4, max_yaw_rate=1.0, stick_limit=50)
        self.assertEqual(rc, [-50, 50, 50, -50])

        # Deadband zeroes tiny noise
        rc_zero = twist_to_rc(0.005, -0.005, 0.001, 0.01)
        self.assertEqual(rc_zero, [0, 0, 0, 0])

        # Overspeed clamps to stick_limit
        rc_clamped = twist_to_rc(5.0, -5.0, -5.0, -5.0, stick_limit=40)
        self.assertEqual(rc_clamped, [40, 40, -40, 40])


if __name__ == "__main__":
    unittest.main()
