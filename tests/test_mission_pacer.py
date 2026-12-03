#!/usr/bin/env python3
"""用可控定位时序复现漏点、连续通过及长航段。"""

import sys
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "bridge_nodes"))
from common.frames import Calib
from planner.cmd_stream import CmdStream, TourPacer, TRAJECTROY_STATUS_ABORT


class MissionPacerTest(unittest.TestCase):
    def make_pacer(self, targets, **options):
        self.logs = []
        return TourPacer(targets, 0.0, 0.3, 0.1, 0.2, 40.0, 0.0,
                         log=self.logs.append, leg_speed=2.0, pass_by_m=0.5,
                         pass_by_long_m=1.0, **options)

    def test_pass_at_speed_then_settle_at_final_waypoint(self):
        pacer = self.make_pacer([(5, 0, 2), (10, 0, 2)], final_settle_speed_mps=0.30)
        pacer.step([4.9, 0.45, 2], 2.0, 0.0)
        pacer.step([5.1, 0.45, 2], 2.0, 0.1)
        self.assertEqual(pacer.i_leg, 1)
        self.assertFalse(pacer.dwelling)
        self.assertTrue(any("continuous pass" in line for line in self.logs))

        pacer.step([9.7, 0, 2], 2.0, 2.1)
        pacer.step([10, 0, 2], 0.5, 2.3)
        pacer.step([10, 0, 2], 0.5, 2.6)
        self.assertFalse(pacer.done)
        pacer.step([10, 0, 2], 0.2, 2.8)
        self.assertTrue(pacer.done)

    def test_crossing_rejects_wrong_direction_and_pose_jump(self):
        pacer = self.make_pacer([(5, 0, 2), (10, 0, 2)])
        for t, x in enumerate([5.2, 5.2, 4.8, 1, 5.2]):
            pacer.step([x, 0.45, 2], 2.0, t * 0.1)
            self.assertEqual(pacer.i_leg, 0)

    def test_requested_passage_is_not_preempted_by_arrival_radius(self):
        pacer = self.make_pacer([(5, 0, 2), (5, 10, 2)], arrival_3d=True,
                                passage_velocities_w=[(.9, 0, 0), (0, 0, 0)])
        pacer.step([3, 0, 2], .9, 0.0)
        pacer.step([4.75, 0, 2], .9, 1.0)
        pacer.step([4.85, 0, 2], .05, 1.4)
        self.assertEqual(pacer.i_leg, 0)
        pacer.step([5.03, .01, 2], .9, 1.6)
        self.assertEqual(pacer.i_leg, 1)
        self.assertFalse(pacer.dwelling)

    def test_final_pass_uses_incoming_plane_without_settling_or_dwell(self):
        pacer = self.make_pacer([(5, 0, 2), (10, 0, 2)], final_pass_by=True,
                                final_settle_speed_mps=.30, arrival_3d=True)
        pacer.step([4.9, 0, 2], 2.0, 0.0)
        pacer.step([5.1, 0, 2], 2.0, .1)
        pacer.step([9.9, .4, 2], 2.0, 2.5)
        self.assertFalse(pacer.done)
        pacer.step([10.1, .4, 2], 2.0, 2.6)
        self.assertTrue(pacer.done)
        self.assertFalse(pacer.dwelling)

    def test_spatial_crossing_rejects_wrong_altitude(self):
        pacer = self.make_pacer([(5, 0, 3), (10, 0, 4)], arrival_3d=True)
        pacer.step([4.9, 0, 2], 2.0, 0.0)
        pacer.step([5.1, 0, 2], 2.0, 0.1)
        self.assertEqual(pacer.i_leg, 0)
        pacer.step([5.15, 0, 3.1], 2.0, 0.2)
        self.assertEqual(pacer.i_leg, 1)

    def test_final_pass_respects_its_tighter_radius(self):
        pacer = self.make_pacer([(5, 0, 2), (10, 0, 2)], final_pass_by=True,
                                final_arrive_m=.25, arrival_3d=True)
        pacer.step([4.9, 0, 2], 2.0, 0.0)
        pacer.step([5.1, 0, 2], 2.0, .1)
        pacer.step([9.9, .38, 2], 1.1, 2.5)
        pacer.step([10.1, .38, 2], 1.1, 2.6)
        self.assertFalse(pacer.done)
        pacer.step([10.02, .23, 2], .9, 2.8)
        self.assertTrue(pacer.done)

    def test_timeout_on_intermediate_leg_never_skips_waypoint(self):
        pacer = self.make_pacer([(5, 0, 2), (10, 0, 2)])
        pacer.step([0, 0, 2], 0.0, 0.0)
        pacer.step(None, None, 41.0)
        pacer.step([5, 0, 2], 0.0, 42.0)
        self.assertTrue(pacer.failed)
        self.assertEqual(pacer.i_leg, 0)
        self.assertFalse(pacer.done)
        self.assertIn("leg 1 timeout", pacer.failure_reason)

    def test_timeout_at_terminal_reports_abort_and_holds_latest_position(self):
        pacer = self.make_pacer([(10, 0, 2)])
        pacer.step([3, 0, 2], 0.0, 0.0)
        pacer.step([4, 0, 2], 0.0, 41.0)
        cal = Calib.predicted(world_axes="body")
        target = cal.R_WL.T @ (np.array([10, 0, 2]) - cal.t_WL)
        sample = CmdStream(pacer, 50, [target], calib=cal).sample()
        self.assertFalse(sample.completed)
        self.assertEqual(sample.trajectory_flag, TRAJECTROY_STATUS_ABORT)
        np.testing.assert_allclose(cal.R_WL @ sample.p + cal.t_WL, [4, 0, 2], atol=1e-10)
        self.assertFalse(any("TOUR COMPLETE" in line for line in self.logs))

    def test_unsettled_terminal_waypoint_times_out_even_inside_gate(self):
        pacer = self.make_pacer([(10, 0, 2)], final_settle_speed_mps=0.30)
        pacer.step([8, 0, 2], 1.0, 0.0)
        pacer.step([10, 0, 2], 1.0, 2.0)
        pacer.step([10, 0, 2], 1.0, 41.0)
        self.assertTrue(pacer.failed)
        self.assertIn("did not settle", pacer.failure_reason)

    def test_intermediate_waypoint_with_dwell_keeps_settle_and_hold(self):
        pacer = self.make_pacer([(5, 0, 2), (10, 0, 2)], holds=[1.0, 0.0])
        pacer.step([4.9, 0.45, 2], 2.0, 0.0)
        pacer.step([5.1, 0.45, 2], 2.0, 0.1)
        self.assertEqual(pacer.i_leg, 0)
        pacer.step([5, 0, 2], 0.05, 0.2)
        self.assertTrue(pacer.dwelling)
        pacer.step([5, 0, 2], 0.0, 1.3)
        self.assertEqual(pacer.i_leg, 1)

    def test_long_leg_has_nominal_flight_time_plus_timeout_budget(self):
        pacer = self.make_pacer([(0, 102, 2)], scale_leg_timeout=True)
        pacer.step([0, 2, 2], 2.0, 0.0)
        pacer.step([0, 84, 2], 2.0, 41.0)
        self.assertFalse(pacer.failed)
        pacer.step([0, 102, 2], 0.0, 51.0)
        self.assertTrue(pacer.done)


if __name__ == "__main__":
    unittest.main()
