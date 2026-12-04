"""Exercise the LYG adapter's geometry and gating without a camera or ROS."""

import json
import math
from pathlib import Path
import sys
from tempfile import TemporaryDirectory
from types import SimpleNamespace
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))

from mocap_real_deploy.lyg_odometry import LygTracker, lyg_frame_type, position_enu, read_obstacles, rotation_enu_flu
from common import frames

try:
    from google.protobuf.message import DecodeError
except ImportError:
    DecodeError = None


def rigid(identifier, xyz=(0.0, 0.0, 1000.0), euler=(0.0, 0.0, 0.0), tracked=True):
    x, y, z = xyz
    euler_x, euler_y, euler_z = euler
    return SimpleNamespace(
        Id=identifier,
        X=x,
        Y=y,
        Z=z,
        IsTrack=tracked,
        eulerAngle=SimpleNamespace(X=euler_x, Y=euler_y, Z=euler_z),
        HasField=lambda name: name == "eulerAngle",
    )


def frame(identifier, *rigids):
    return SimpleNamespace(FrameId=identifier, rigidBodys=list(rigids))


class LygOdometryTest(unittest.TestCase):
    @unittest.skipIf(DecodeError is None, "Wire test requires python3-protobuf")
    def test_decodes_lyg_wire_packet_without_sdk(self):
        # Synthetic packet serialized by the original LYG schema, including
        # unused timestamp, standalone marker, rigid name and quaternion.
        packet = bytes.fromhex(
            "08 ac 02 10 95 9a ef 3a 1a 07 08 0b 1d 00 00 48 45 "
            "22 39 08 07 12 09 72 65 66 65 72 65 6e 63 65 1d 00 00 7a 43 25 00 00 fa c3 "
            "2d 00 40 9c 44 35 6d e7 fb 3d 4d 00 00 80 3f 50 01 "
            "72 0f 0d 00 00 20 41 15 00 00 70 c1 1d 00 00 96 42 "
            "22 13 08 0c 1d 00 00 96 44 25 00 00 16 45 2d 00 00 e1 44 50 01"
        )
        frame_type = lyg_frame_type()
        mocap_frame = frame_type.FromString(packet)
        self.assertEqual(mocap_frame.FrameId, 300)
        aircraft, obstacle = mocap_frame.rigidBodys
        self.assertEqual((aircraft.Id, obstacle.Id), (7, 12))
        self.assertTrue(aircraft.IsTrack and obstacle.IsTrack)
        np.testing.assert_allclose(position_enu(aircraft), [0.25, -0.50, 1.25])
        np.testing.assert_allclose(position_enu(obstacle), [1.20, 2.40, 1.80])
        self.assertEqual((aircraft.eulerAngle.X, aircraft.eulerAngle.Y, aircraft.eulerAngle.Z), (10., -15., 75.))
        self.assertFalse(obstacle.HasField("eulerAngle"))
        with self.assertRaises(DecodeError):
            frame_type.FromString(packet[:-1])

    def test_enu_position_and_legacy_mavlink_orientation(self):
        body = rigid(0, (250.0, 500.0, 2000.0), (10.0, 15.0, 75.0))
        np.testing.assert_allclose(position_enu(body), [0.25, 0.50, 2.0])
        world_rotation = rotation_enu_flu(body)
        ned_rotation = frames.P_NED_ENU @ world_rotation @ frames.F_FRD_FLU
        roll = math.degrees(math.atan2(ned_rotation[2, 1], ned_rotation[2, 2]))
        pitch = math.degrees(math.asin(-ned_rotation[2, 0]))
        yaw = math.degrees(math.atan2(ned_rotation[1, 0], ned_rotation[0, 0]))
        np.testing.assert_allclose([roll, pitch, yaw], [15.0, 10.0, -75.0])
        np.testing.assert_allclose(rotation_enu_flu(rigid(0))[:, 0], [0.0, 1.0, 0.0])

    def test_uses_consecutive_received_samples_and_body_flu_twist(self):
        tracker = LygTracker(0, {})
        self.assertIsNone(tracker.update(frame(0, rigid(0)), 100.0))
        # A north-facing vehicle moving east has negative lateral (left) velocity.
        result = tracker.update(frame(1, rigid(0, (20.0, 0.0, 1000.0))), 100.02)
        self.assertIsNotNone(result)
        np.testing.assert_allclose(result.velocity_flu, [0.0, -1.0, 0.0], atol=1e-9)
        np.testing.assert_allclose(
            frames.R_from_q(result.orientation_wxyz)[:, 0], [0.0, 1.0, 0.0], atol=1e-9
        )
        self.assertIsNone(tracker.update(frame(1, rigid(0)), 100.03))
        self.assertIsNone(tracker.update(frame(0, rigid(0)), 100.04))
        self.assertIsNone(tracker.update(frame(2, rigid(0)), 100.40))
        self.assertIsNotNone(tracker.update(frame(3, rigid(0)), 100.42))

    def test_publisher_restart_recovers_after_gap_with_fresh_velocity_samples(self):
        tracker = LygTracker(0, {2: 0.2})
        marker = rigid(2, (1000.0, 2000.0, 1200.0))
        self.assertIsNone(tracker.update(frame(401, rigid(0), marker), 20.00))
        self.assertIsNotNone(tracker.update(frame(402, rigid(0), marker), 20.02))
        points = tracker.points
        self.assertIsNone(tracker.update(frame(0, rigid(0), marker), 20.10))
        self.assertEqual(tracker.last_frame, 402)
        self.assertIsNone(tracker.update(frame(22, rigid(0), marker), 20.55))
        sample = tracker.update(frame(23, rigid(0, (20.0, 0.0, 1000.0)), marker), 20.57)
        self.assertIsNotNone(sample)
        np.testing.assert_allclose(sample.velocity_flu, [0.0, -1.0, 0.0], atol=1e-9)
        self.assertIs(tracker.points, points)

    def test_reports_only_the_exact_tracked_body_and_valid_euler(self):
        tracker = LygTracker(0, {})
        self.assertIsNone(tracker.update(frame(1, rigid(1)), 100.01))
        self.assertIsNone(tracker.update(frame(2, rigid(0, tracked=False)), 100.02))
        self.assertIsNone(tracker.update(frame(3, rigid(0), rigid(0)), 100.03))
        self.assertIsNone(tracker.update(frame(4, rigid(0, euler=(0.0, math.nan, 0.0))), 100.04))
        body = rigid(0)
        body.HasField = lambda _: False
        self.assertIsNone(tracker.update(frame(5, body), 100.05))
        self.assertIsNone(tracker.update(frame(6, rigid(0)), 100.06))
        self.assertIsNotNone(tracker.update(frame(7, rigid(0)), 100.08))

    def test_static_sphere_is_latched_and_missing_marker_pauses_both_outputs(self):
        tracker = LygTracker(0, {2: 0.2})
        self.assertIsNone(tracker.update(frame(1, rigid(0)), 20.00))
        marker = rigid(2, (1000.0, 2000.0, 1200.0))
        self.assertIsNone(tracker.update(frame(2, rigid(0), marker), 20.02))
        self.assertIsNotNone(tracker.update(frame(3, rigid(0), marker), 20.04))
        points = tracker.points
        center = [1.0, 2.0, 1.2]
        offsets = points - center
        np.testing.assert_allclose(offsets.min(axis=0), [-0.2] * 3)
        np.testing.assert_allclose(offsets.max(axis=0), [0.2] * 3)
        self.assertTrue((np.linalg.norm(offsets, axis=1) <= 0.200001).all())
        self.assertTrue(np.any(np.linalg.norm(offsets, axis=1) < 1e-12))
        self.assertIsNone(tracker.update(frame(4, rigid(0)), 20.06))
        marker_close = rigid(2, (1040.0, 2000.0, 1200.0))
        self.assertIsNone(tracker.update(frame(5, rigid(0), marker_close), 20.08))
        self.assertIsNotNone(tracker.update(frame(6, rigid(0), marker_close), 20.10))
        self.assertIs(points, tracker.points)

    def test_moving_any_latched_marker_latches_out_even_if_another_disappears(self):
        tracker = LygTracker(0, {2: 0.2, 3: 0.3})
        marker2 = rigid(2, (1000.0, 2000.0, 1200.0))
        marker3 = rigid(3, (1500.0, 2500.0, 1500.0))
        self.assertIsNone(tracker.update(frame(1, rigid(0), marker2, marker3), 20.00))
        marker2_moved = rigid(2, (1060.0, 2000.0, 1200.0))
        self.assertIsNone(tracker.update(frame(2, rigid(0), marker2_moved), 20.02))
        self.assertIn("marker 2 moved", tracker.fault)
        self.assertIsNone(tracker.update(frame(3, rigid(0), marker2, marker3), 20.04))
        self.assertIsNone(tracker.update(frame(4, rigid(0), marker2, marker3), 20.06))

    def test_bad_obstacle_specs_cannot_become_a_cloud(self):
        self.assertEqual(read_obstacles(None, 0), {})
        with TemporaryDirectory() as directory:
            path = Path(directory) / "obstacles.json"
            path.write_text(json.dumps([{"id": 2, "radius_m": 0.2}]), encoding="utf-8")
            self.assertEqual(read_obstacles(path, 0), {2: 0.2})
            for entries in (
                [], [{"id": 0, "radius_m": 0.2}], [{"id": 3, "radius_m": -0.2}],
                [{"id": 3, "radius_m": 2.0}], [{"id": 3, "radius_m": math.nan}],
                [{"id": 3, "radius_m": 0.2}, {"id": 3, "radius_m": 0.4}],
            ):
                with self.subTest(entries=entries):
                    path.write_text(json.dumps(entries), encoding="utf-8")
                    with self.assertRaises(ValueError):
                        read_obstacles(path, 0)


if __name__ == "__main__":
    unittest.main()
