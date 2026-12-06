#!/usr/bin/env python3
"""验证评分窗、飞行折返和实际仿真机体净空。"""

import csv
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from lidar_stall import scan_report
from score_sitl import (World, clearance, clearance_samples, descending_speed_summary,
                        direct_leg_obstructions, ordered_hits, score)


class SitlScoreTest(unittest.TestCase):
    def setUp(self):
        temporary = tempfile.TemporaryDirectory()
        self.addCleanup(temporary.cleanup)
        self.run = Path(temporary.name)
        self.world = self.run / "world.yaml"
        self.world.write_text("arena: {walls: {x: [-4, 4], y: [-3, 12]}, ceiling_z: 5}\n",
                              encoding="utf-8")

    def write_csv(self, name, header, rows):
        with (self.run / name).open("w", encoding="utf-8", newline="") as f:
            writer = csv.writer(f)
            writer.writerow(header.split(","))
            writer.writerows(rows)

    def write_short_route(self, landed="False", descend=True, handoff_speed=None):
        t = np.linspace(10., 20., 101)
        north = np.interp(t, [10, 11, 12, 14, 15, 17, 18], [0, 0, 2, 5, 3, 8, 8])
        up = np.minimum((t - 10.) * 2., 2.)
        if descend:
            up = np.minimum(up, np.interp(t, [18.2, 19.8], [2., 0.]))
        vn, vu = np.gradient(north, t), np.gradient(up, t)
        if handoff_speed is not None:
            vn[np.isclose(t, 18.)] = handoff_speed
        self.write_csv("tap.csv", "t_sim_us,pe,pn,pd,ve,vn,vd",
                       zip(t * 1e6, 0*t, north, -up, 0*t, vn, -vu))
        self.write_csv("phase.csv", "t_wall,t_sim_us,phase",
                       [(100., 10_000_000, "takeoff"), (101., 11_000_000, "leg2"),
                        (108., 18_000_000, "land"), (110., 20_000_000, "done")])
        # 故意让 LIO 时间落在评分窗外，验证使用发送时间与 supervisor 的配准。
        self.write_csv("setpoints.csv", "t_sim_us,cmd_x,cmd_y,cmd_z,wire_tx_mono_us",
                       zip(0*t, 0.05 + 0*t, north, up, (t + 90.) * 1e6))
        (self.run / "traj.log").write_text("MISSION_TARGETS [[0,0,2],[0,2,2],[0,8,2]]\n",
                                          encoding="utf-8")
        if landed is not None:
            (self.run / "fcu_client.log").write_text(f"[  19.80] landed: armed={landed} mode=LAND\n",
                                                    encoding="utf-8")

    def test_grade_short_route_with_real_reverse_and_wire_clock(self):
        self.write_short_route()
        report = score(self.run, self.world, .18, .50, .40)
        self.assertEqual(report["status"], "pass")
        self.assertEqual(report["clearance_window_s"], [10., 20.])
        self.assertEqual(report["landing"]["status"], "completed")
        self.assertTrue(report["terminal"]["ok"])
        self.assertEqual(report["waypoints"]["reached"], 3)
        self.assertAlmostEqual(report["path"]["midleg_reverse_m"], 2., places=6)
        self.assertIn("top90_min", report["path"]["midleg_speed_descending_mps"])
        self.assertGreater(report["path"]["path_ratio"], 1.3)
        self.assertAlmostEqual(report["path"]["cross_track_m"]["p90"], 0.)
        self.assertAlmostEqual(report["path"]["altitude_error_m"]["p90"], 0.)
        horizontal = report["horizontal_speed"]
        self.assertEqual(horizontal["window_s"], [11., 18.])
        self.assertAlmostEqual(horizontal["distance_m"], 11.6)
        self.assertAlmostEqual(horizontal["mean_mps"], 11.6 / 7.)
        self.assertAlmostEqual(report["tracking"]["xyz_m"]["p90"], .05)
        self.assertIn("wire_tx", report["tracking"]["timestamp"])
        (self.run / "phase.csv").unlink()
        with self.assertRaises(OSError):
            score(self.run, self.world, .18, .50, .40)

    def test_flythrough_handoff_speed_and_landing_are_scored_separately(self):
        self.write_short_route(handoff_speed=1.)
        self.assertFalse(score(self.run, self.world, .18, .50, .40)["terminal"]["ok"])
        with (self.run / "traj.log").open("a", encoding="utf-8") as stream:
            stream.write("MISSION_FINAL_MODE pass\n")
        report = score(self.run, self.world, .18, .50, .40)
        self.assertEqual(report["status"], "pass")
        self.assertEqual(report["terminal"]["speed_mps"], 1.)
        self.assertEqual(report["landing"]["speed_limit_mps"], .40)

    def test_descending_speed_threshold_covers_fraction_of_samples(self):
        values = [3, 8, 1, 5, 11, 4, 10, 2, 6, 9, 7]
        self.assertEqual(descending_speed_summary(values),
                         {"peak": 11, "top10_min": 10, "top50_min": 6, "top90_min": 2})
        self.assertIsNone(descending_speed_summary([]))

    def test_done_does_not_prove_landing(self):
        for state, descend, expected in (("True", True, "fail"),
                                        ("False", False, "fail"),
                                        (None, True, "insufficient_data")):
            with self.subTest(state=state, descend=descend):
                (self.run / "fcu_client.log").unlink(missing_ok=True)
                self.write_short_route(landed=state, descend=descend)
                report = score(self.run, self.world, .18, .50, .40)
                self.assertEqual(report["status"], expected)
                self.assertFalse(report["land_phase_done"])

    def test_descent_contact_fails_completion(self):
        self.write_short_route()
        with self.world.open("a", encoding="utf-8") as stream:
            stream.write("pillars: [{x: 0, y: 8, r: 0.1, z1: 0.5}]\n")
        report = score(self.run, self.world, .18, .50, .40)
        self.assertEqual(report["landing"]["status"], "completed")
        self.assertEqual(report["status"], "fail")
        self.assertGreater(report["clearance"]["contact_samples"], 0)
        self.assertLess(report["clearance"]["worst_xyz_m"][2], .5)

    def test_scan_scope_counts_empty_cost_and_requires_each_tick(self):
        path = self.run / "scans.csv"
        rows = [
            (900_000, 150, 100, "ok"),
            (1_000_000, 2, 100, "ok"),
            (1_100_000, 103, 0, "empty"),
            (1_200_000, -1, 0, "truth_hole"),
            (1_300_000, 10, 100, "ok"),
            (1_400_000, 200, 100, "ok"),
        ]
        header = "t_start_us,cast_ms,points,reason"
        self.write_csv(path.name, header, rows)
        report = scan_report(path, 999_500, 1_350_000, 100_000)
        self.assertEqual(report["cast_p50_ms"], 10)
        self.assertEqual(report["cast_max_ms"], 103)
        self.assertEqual(report["skipped"], 2)
        self.assertEqual((report["recorded_ticks"], report["expected_ticks"]), (4, 4))
        self.write_csv(path.name, header, rows[:3] + rows[4:])
        report = scan_report(path, 999_500, 1_350_000, 100_000)
        self.assertEqual((report["recorded_ticks"], report["expected_ticks"]), (3, 4))

    def test_rejects_a_modified_world(self):
        (self.run / "manifest.json").write_text('{"world":{"sha256":"different"}}', encoding="utf-8")
        with self.assertRaisesRegex(ValueError, "world YAML differs"):
            score(self.run, self.world, .18, .50, .40)

    def test_rejects_out_of_order_truth_visits(self):
        y = np.linspace(0, 5, 51)
        position = np.column_stack([0*y, y, 2+0*y])
        hits = ordered_hits(y, position, np.array([[0, 4, 2], [0, 2, 2]]), .50)
        self.assertEqual(len(hits), 1)

    def test_flags_a_blocked_direct_leg_using_rectangular_pillar_sections(self):
        world = World(ceiling_z=None)
        world.rect_prisms = np.array([[1., 0., .08, .22, .0, 1.5, 2.0],
                                      [1., 0., .16, .10, .0, 2.0, 2.5]])
        route = np.array([[0., 0., 2.1], [2., 0., 2.1], [2., 2., 2.1]])
        blocked = direct_leg_obstructions(route, world, .18)
        self.assertEqual([(leg["from"], leg["to"]) for leg in blocked], [(1, 2)])
        self.assertLess(blocked[0]["minimum_trunk_clearance_m"], -.25)
        detour = np.array([[1., .55, 2.1]])
        self.assertGreater(clearance(detour, world, .18)["minimum_m"], .10)

    def test_rotated_box_body_and_wall_clearance(self):
        world = World(ceiling_z=5., walls={"x": [-1, 1], "y": [-1, 1]},
                      obbs=np.array([[0., 0., .10, np.pi/4, 0., 2.1]]),
                      pillars=np.array([[0., 0., .10, 2.1, 4.2]]))
        box = clearance(np.array([[.30, 0, 2.]]), world, .18)
        circle = clearance(np.array([[.30, 0, 3.]]), world, .18)
        top = clearance(np.array([[0, 0, 4.5]]), world, .18)
        wall = clearance(np.array([[.9, 0, 3.]]), world, .18)
        self.assertLess(box["minimum_m"], 0.)
        self.assertAlmostEqual(circle["minimum_m"], .02)
        self.assertAlmostEqual(top["minimum_m"], .12)
        self.assertAlmostEqual(wall["minimum_m"], -.08)

    def test_interpolated_clearance_bound_detects_unresolved_crossing(self):
        world = World(ceiling_z=None, pillars=np.array([[0., 0., .10, 0., 3.]]))
        endpoints = np.array([[-1., 0., 2.], [1., 0., 2.]])
        result = clearance(endpoints, world, .225)
        self.assertEqual(result["contact_samples"], 0)
        self.assertAlmostEqual(result["linear_interpolation_lower_bound_m"], -.325)
        safe_segment = np.array([[0., .6, 2.], [0., .7, 2.]])
        self.assertAlmostEqual(clearance(safe_segment, world, .225)["linear_interpolation_lower_bound_m"], .275)

    def test_dense_shape_pruning_preserves_the_full_distance_series(self):
        rng = np.random.default_rng(32)
        x, y = rng.uniform(-8, 8, (2, 90))
        hx, hy = rng.uniform(.04, .24, (2, 90))
        yaw = rng.uniform(0., np.pi, len(x))
        low = rng.uniform(-.5, 2., len(x))
        high = low + rng.uniform(.3, 3., len(x))
        points = np.column_stack((np.linspace(-7., 7., 280), np.cos(np.arange(280) / 25),
                                  1.5 + .5 * np.sin(np.arange(280) / 15)))
        for bank, cols in (("rect_prisms", (x, y, hx, hy, yaw, low, high)),
                           ("obbs", (x, y, hx, yaw, low, high)),
                           ("boxes", (x, y, hx, low, high)),
                           ("pillars", (x, y, hx, low, high))):
            with self.subTest(bank=bank):
                rows = np.column_stack(cols)
                world = World(ceiling_z=4.)
                setattr(world, bank, rows)
                result = clearance_samples(points, world, .225)[0]
                halves = []
                for half in np.array_split(rows, 2):
                    setattr(world, bank, half)
                    halves.append(clearance_samples(points, world, .225)[0])
                np.testing.assert_allclose(result, np.minimum(*halves), atol=1e-12)


if __name__ == "__main__":
    unittest.main()
