"""Simulate the FCU/LIO state checks without ROS, pymavlink, or hardware."""

import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bridge_nodes"))

from mavlink.bridge_node import BridgeProcess, CmdRelay
from mavlink.real_gate import RealMissionGate
from planner.cmd_stream import TRAJECTORY_STATUS_COMPLETED, TRAJECTORY_STATUS_READY


class RealMissionGateTest(unittest.TestCase):
    now = 100.0
    lio = (0.0, 0.0, 2.0)
    relative_ekf = 1 | 2 | 8 | 32
    absolute_ekf = 1 | 2 | 16 | 32

    def setUp(self):
        self.gate = RealMissionGate(2.0)
        self.fcu = SimpleNamespace(
            armed=True,
            mode="GUIDED",
            landed_state=2,
            ekf_flags=self.relative_ekf,
            last_heartbeat_us=99_900_000,
            last_position_us=99_900_000,
            last_ekf_us=99_900_000,
            last_landed_us=99_900_000,
            pos=(0.03, 0.04, 2.05),
            vel=(0.04, 0.03, 0.0),
        )

    def readiness(self, *, start=False, nav_ok=True, lio=lio, **overrides):
        fcu = SimpleNamespace(**(vars(self.fcu) | overrides))
        return self.gate.readiness(fcu, self.now, nav_ok, lio, start=start)

    def test_valid_relative_and_absolute_navigation(self):
        self.assertIsNone(self.readiness(start=True))
        self.assertIsNone(self.readiness(start=True, ekf_flags=self.absolute_ekf))

    def test_arm_mode_airborne_conditions_apply_after_start(self):
        for changes, fragment in (
            ({"armed": False}, "armed"),
            ({"mode": "LOITER"}, "GUIDED"),
            ({"landed_state": -1}, "IN_AIR"),
            ({"landed_state": 1}, "IN_AIR"),
            ({"landed_state": 3}, "IN_AIR"),
            ({"landed_state": 4}, "IN_AIR"),
        ):
            with self.subTest(changes=changes):
                self.assertIn(fragment, self.readiness(**changes))

    def test_telemetry_must_be_fresh(self):
        for field, value, fragment in (
            ("last_heartbeat_us", 97_400_000, "heartbeat"),
            ("last_position_us", 99_690_000, "local position"),
            ("last_ekf_us", 98_900_000, "EKF status"),
            ("last_landed_us", 0, "landed state"),
            ("last_landed_us", 98_900_000, "landed state"),
            ("last_heartbeat_us", 100_100_000, "heartbeat"),
        ):
            with self.subTest(field=field, value=value):
                self.assertIn(fragment, self.readiness(**{field: value}))

    def test_requires_healthy_ekf_components(self):
        for flags in (0, 2 | 8 | 32, 1 | 8 | 32, 1 | 2 | 32, 1 | 2 | 8,
                      self.relative_ekf | 128, self.relative_ekf | 1024):
            with self.subTest(flags=flags):
                self.assertIn("EKF", self.readiness(ekf_flags=flags))

    def test_requires_fresh_finite_lio_and_fcu_data(self):
        self.assertIn("external odometry", self.readiness(nav_ok=False))
        self.assertIn("invalid", self.readiness(lio=None))
        self.assertIn("invalid", self.readiness(lio=(1.0, 2.0)))
        self.assertIn("invalid", self.readiness(pos=(0.0, math.nan, 2.0)))
        self.assertIn("invalid", self.readiness(vel=(0.0, 0.0, math.inf)))

    def test_fcu_and_lio_must_agree_after_start(self):
        self.assertIn("horizontal mismatch", self.readiness(pos=(0.4, 0.4, 2.0)))
        self.assertIn("altitude mismatch", self.readiness(pos=(0.0, 0.0, 2.3)))
        self.assertIsNone(self.readiness(pos=(0.4, 0.25, 1.8)))

    def test_only_start_checks_mission_altitude_and_hover_speed(self):
        low_hover = {"pos": (0.0, 0.0, 1.6), "lio": (0.0, 0.0, 1.6)}
        moving = {"vel": (0.2, 0.2, 0.2)}
        self.assertIn("mission altitude", self.readiness(start=True, **low_hover))
        self.assertIsNone(self.readiness(**low_hover))
        self.assertIn("m/s", self.readiness(start=True, **moving))
        self.assertIsNone(self.readiness(**moving))

    def test_limits_can_be_configured_and_invalid_limits_are_rejected(self):
        self.gate = RealMissionGate(2.0, max_xy_error=0.05, max_position_age=0.05)
        self.assertIn("local position", self.readiness())
        self.assertIn("horizontal mismatch",
                      self.readiness(last_position_us=99_980_000, pos=(0.1, 0.0, 2.0)))
        with self.assertRaises(ValueError):
            RealMissionGate(2.0, max_z_error=0.0)
        with self.assertRaises(ValueError):
            RealMissionGate(2.0, max_position_age=math.nan)
        with self.assertRaises(ValueError):
            RealMissionGate(math.inf)


class RealRelayTest(unittest.TestCase):
    def setUp(self):
        self.process = object.__new__(BridgeProcess)
        self.process.args = SimpleNamespace(silence_abort_s=0.25)
        self.process.real_start = None
        self.process.real_stop_reason = None
        self.process.real_readiness = lambda now: None
        self.process.source_is_fresh = lambda stamp, age: True
        self.process.log = lambda message: None
        self.process.relay = CmdRelay(None, None)

    def sample(self, received, stamp, flag=TRAJECTORY_STATUS_READY):
        self.process.relay.newest_wall = received
        self.process.relay.newest_source_us = stamp
        self.process.relay.newest = SimpleNamespace(trajectory_flag=flag)

    def test_real_readiness_rejects_missing_or_outdated_map_before_fcu_use(self):
        self.process.source_is_fresh = lambda stamp, age: 10_000_000 - age * 1e6 <= stamp <= 10_000_000
        for stamp in (0, 9_400_000, 10_100_000):
            self.process.real_map_stamp_us = stamp
            self.assertIn("ROG-Map", BridgeProcess.real_readiness(self.process, 10.0))

    def test_no_transmission_before_or_from_the_trigger(self):
        self.sample(9.9, 999)
        self.process.update_real_relay(10.0)
        self.assertFalse(self.process.relay.enabled)
        self.process.real_start = (10.0, 1000)
        self.sample(10.02, 999)
        self.process.update_real_relay(10.05)
        self.assertFalse(self.process.relay.enabled)
        self.sample(10.06, 1001)
        self.process.update_real_relay(10.08)
        self.assertTrue(self.process.relay.enabled)

    def test_stale_pva_and_mode_loss_revoke_the_session(self):
        for reason, tick in (("stale setpoint", 10.40), ("FCU left GUIDED", 10.10)):
            with self.subTest(reason=reason):
                self.setUp()
                self.process.real_start = (10.0, 1000)
                self.sample(10.05, 1001)
                self.process.update_real_relay(10.06)
                self.assertTrue(self.process.relay.enabled)
                if tick < 10.40:
                    self.process.real_readiness = lambda now: reason
                self.process.update_real_relay(tick)
                self.assertFalse(self.process.relay.enabled)
                self.assertIsNotNone(self.process.real_stop_reason)
                self.process.real_readiness = lambda now: None
                self.sample(10.41, 1002)
                self.process.update_real_relay(10.42)
                self.assertFalse(self.process.relay.enabled)

    def test_completion_withholds_the_final_command(self):
        self.process.real_start = (10.0, 1000)
        self.sample(10.05, 1001, TRAJECTORY_STATUS_COMPLETED)
        self.process.update_real_relay(10.06)
        self.assertFalse(self.process.relay.enabled)
        self.assertEqual(self.process.real_stop_reason, "mission completed")


if __name__ == "__main__":
    unittest.main()
