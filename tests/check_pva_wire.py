#!/usr/bin/env python3
"""Check the relay and actual MAVLink encoding without ROS or SITL."""
import argparse
import csv
import io
from pathlib import Path
import sys
import tempfile
import time
from types import SimpleNamespace as NS
import unittest
from unittest.mock import patch

import numpy as np
from pymavlink.dialects.v20 import ardupilotmega

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bridge_nodes"))
from common.frames import Calib, R_z
from mavlink.base import LocalState
from mavlink.bridge_node import BridgeProcess, CmdRelay, add_bridge_arguments
from mavlink.mavlink_impl import MavlinkBridge
from planner.cmd_stream import FRAME_L, TRAJECTROY_STATUS_ABORT, TRAJECTORY_STATUS_READY
from supervisor.supervisor import Supervisor, geofence_verdict
from thin.planner_source_super import apply_super_reference


def vec(values):
    return NS(x=values[0], y=values[1], z=values[2])


def header(sec):
    return NS(frame_id=FRAME_L, stamp=NS(sec=sec, nanosec=25_000))


class WireTest(unittest.TestCase):
    def setUp(self):
        self.stream = io.BytesIO()
        self.bridge = MavlinkBridge.__new__(MavlinkBridge)
        self.bridge.mav = NS(target_system=1, target_component=1,
                             mav=ardupilotmega.MAVLink(self.stream))
        self.bridge._sent_positions = self.bridge._sent_nav = 0
        self.bridge._state = LocalState(last_position_us=4, position_sample=(5, 4, (1, 2, 3), (4, 5, 6)))
        self.calib = Calib.predicted(spawn_heading_deg=0.0, world_axes="body")
        # A nonidentity rotation plus a translation distinguishes p, v, and a mapping.
        self.calib.t_WL = np.array([10.0, 20.0, 30.0])
        parser = argparse.ArgumentParser()
        add_bridge_arguments(parser)
        self.args = parser.parse_args(["--fields", "posvelacc", "--nav-max-age-s", "0.1"])

    def packets(self):
        return ardupilotmega.MAVLink(None).parse_buffer(self.stream.getvalue()) or []

    def command(self, flag=TRAJECTORY_STATUS_READY, p=(1, 2, 3)):
        return NS(header=header(10), position=vec(p), velocity=vec((4, 5, 6)),
                  acceleration=vec((7, 8, 9)), yaw=0.3, yaw_dot=0.4,
                  trajectory_id=1, trajectory_flag=flag)

    def test_pva_encoding_and_log_timestamps(self):
        with tempfile.TemporaryDirectory() as directory:
            wire = Path(directory) / "wire.csv"
            setpoints = Path(directory) / "setpoints.csv"
            self.args.wire_log = str(wire)
            self.args.setpoint_log = str(setpoints)
            process = BridgeProcess(self.args, bridge=self.bridge)
            process.calib = self.calib
            process.fcu_odom_pub = None
            process.lio["t_us"] = 8
            process.relay = CmdRelay(self.bridge, self.calib, fields="posvelacc")
            process.open_logs()
            process.relay.enable()
            process.relay.on_cmd(self.command())
            process.tick(time.monotonic())
            process.close_logs()

            pva, = self.packets()
            self.assertEqual(pva.get_msgId(), 84)
            self.assertEqual(pva.coordinate_frame, ardupilotmega.MAV_FRAME_LOCAL_NED)
            self.assertEqual(pva.type_mask, 0x0800)
            self.assertAlmostEqual(pva.yaw, 0.3)
            np.testing.assert_allclose([pva.x, pva.y, pva.z], [21, 8, -33])
            np.testing.assert_allclose([pva.vx, pva.vy, pva.vz], [4, -5, -6])
            np.testing.assert_allclose([pva.afx, pva.afy, pva.afz], [7, -8, -9])
            with wire.open() as stream:
                wire_row, = csv.DictReader(stream)
            with setpoints.open() as stream:
                setpoint_row, = csv.DictReader(stream)
            self.assertEqual(wire_row["cmd_source_us"], "10000025")
            self.assertEqual(setpoint_row["t_sim_us"], "8")
            self.assertEqual(setpoint_row["fcu_boot_ms"], "5")
            self.assertEqual(setpoint_row["fcu_rx_mono_us"], "4")
            self.assertEqual(wire_row["wire_tx_mono_us"], setpoint_row["wire_tx_mono_us"])
            self.assertGreaterEqual(int(wire_row["wire_tx_mono_us"]), int(wire_row["cmd_rx_mono_us"]))

    def test_native_super_yaw_crosses_the_wire_frame_once(self):
        self.calib.R_WL = R_z(np.deg2rad(30.0))
        relay = CmdRelay(self.bridge, self.calib, fields="posvelacc", rate_hz=10.0)
        last_yaw = np.deg2rad(17.0)
        planner_yaws = (float("nan"), -125.0, -115.0, 445.0, float("inf"))
        with patch("mavlink.bridge_node.time.monotonic", return_value=100.0) as clock:
            relay.enable()
            for i, yaw in enumerate(planner_yaws):
                clock.return_value = 100.0 + i * 0.2
                ref = self.command()
                ref.yaw = np.deg2rad(yaw)
                command = self.command()
                command.yaw = last_yaw
                cmd = apply_super_reference(command, ref, self.calib)
                last_yaw = cmd.yaw
                relay.on_cmd(cmd)
                self.assertIsNotNone(relay.tick(clock.return_value))

        packets = self.packets()
        expected_compass_deg = (17.0, -175.0, 175.0, -25.0, -25.0)
        np.testing.assert_allclose(np.rad2deg([msg.yaw for msg in packets]),
                                   expected_compass_deg, rtol=0, atol=2e-5)
        for msg in packets:
            self.assertEqual(msg.type_mask, 0x0800)
            self.assertEqual(msg.yaw_rate, 0.0)

    def test_nonfinite_abort_and_silent_commands_do_not_go_on_wire(self):
        relay = CmdRelay(self.bridge, self.calib, fields="posvelacc", silence_abort_s=0.2)
        relay.enable()
        relay.on_cmd(self.command(p=(float("nan"), 2, 3)))
        self.assertIsNone(relay.tick(time.monotonic()))
        self.assertEqual(relay.n_refused, 1)
        relay.on_cmd(self.command())
        self.assertIsNone(relay.tick(relay.newest_wall + 0.25))
        relay.on_cmd(self.command(flag=TRAJECTROY_STATUS_ABORT))
        self.assertTrue(relay.aborted)
        self.assertIsNone(relay.tick(time.monotonic()))
        self.assertEqual(self.packets(), [])

        supervisor = NS(trigger_sent=True, route_started=False, abort_reason=None,
                        plan={"n": 1, "last_tid": 2, "flag": TRAJECTROY_STATUS_ABORT},
                        log=lambda _: None, set_phase=lambda _: None, pump=lambda _: None)
        self.assertIn("waypoint 2", Supervisor.route(supervisor))

    def odom(self, sec, velocity, position=0.0):
        q = NS(w=2 ** -0.5, x=0.0, y=0.0, z=2 ** -0.5)
        return NS(header=header(sec), pose=NS(pose=NS(position=vec((position, 0, 0)), orientation=q)),
                  twist=NS(twist=NS(linear=vec(velocity))))

    def test_lio_twist_zero_duplicate_age_and_impossible_step(self):
        process = BridgeProcess(self.args, bridge=self.bridge)
        process.calib = self.calib
        with patch("mavlink.bridge_node.time.monotonic", return_value=100.0):
            process.on_lio(self.odom(10, (1, 2, 3)))
        np.testing.assert_allclose(process.lio["v"], [-2, 1, 3])
        process.send_nav_sample(100.01)
        process.send_nav_sample(100.02)
        process.send_nav_sample(100.25)
        self.assertEqual(process.nav_age_refused, 1)
        self.assertEqual(process.nav_sent, 1)

        with patch("mavlink.bridge_node.time.monotonic", return_value=101.0):
            process.on_lio(self.odom(11, (0, 0, 0), position=100.0))
        process.send_nav_sample(101.01)
        process.send_nav_sample(101.02)
        self.assertEqual(process.nav_skipped, 1)
        with patch("mavlink.bridge_node.time.monotonic", return_value=102.0):
            process.on_lio(self.odom(12, (0, 0, 0)))
        process.send_nav_sample(102.01)

        moving, stopped = self.packets()
        self.assertEqual(moving.get_msgId(), 331)
        # The header measures acquisition time. Arrival on this host was at
        # 100/102 seconds in its monotonic clock.
        self.assertEqual(moving.time_usec, 10_000_025)
        self.assertEqual(stopped.time_usec, 12_000_025)
        self.assertEqual(moving.frame_id, ardupilotmega.MAV_FRAME_LOCAL_FRD)
        self.assertEqual(moving.child_frame_id, ardupilotmega.MAV_FRAME_BODY_FRD)
        np.testing.assert_allclose([moving.vx, moving.vy, moving.vz], [1, -2, -3])
        np.testing.assert_allclose([stopped.vx, stopped.vy, stopped.vz], [0, 0, 0])

    def test_rectangle_fence_uses_same_bounds_for_truth_and_ekf(self):
        bounds = (-3, 3, -1, 52)
        tap = NS(n=1, p=(0, 45), last_jump_wall=None, n_jumps=0, fcu_p=None)
        self.assertEqual(geofence_verdict(tap, 13, 10, 2, bounds=bounds), (False, ""))
        self.assertTrue(geofence_verdict(tap, 13, 10, 2)[0])
        tap.p = (0, 54)
        tap.last_jump_wall = 9.0
        tap.fcu_p = (0, 50)
        self.assertFalse(geofence_verdict(tap, 13, 10, 2, bounds=bounds)[0])
        tap.fcu_p = (0, 54)
        self.assertTrue(geofence_verdict(tap, 13, 10, 2, bounds=bounds)[0])


if __name__ == "__main__":
    unittest.main()
