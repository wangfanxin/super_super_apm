#!/usr/bin/env python3
"""验证回归地图可重建，以及飞行半径膨胀后的实际航段连通性。"""

import copy
import math
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import _paths
from check_map_delivery import CELL, INFLATION, bfs_reachable, point_seg_dist
from make_validation_worlds import (AVOIDANCE_LAYOUTS, STRAIGHT_DENSE_WORLD, STRAIGHT_FEATURES_WORLD,
                                    WORLD_NAMES, avoidance_geometry, build_world, render_world,
                                    select_seeded_world)

sys.path.insert(0, _paths.SIM_SRC)
from raycast import World, cast, load_pattern, make_mount_rotation


class ValidationWorldsTest(unittest.TestCase):
    def test_custom_waypoints_preserve_map_and_reject_inconsistent_height(self):
        root = Path(__file__).resolve().parents[1]
        world = root / "sim/worlds/forest_hex20_dense.yaml"
        base = yaml.safe_load(world.read_text(encoding="utf-8"))
        with tempfile.TemporaryDirectory() as directory:
            route = Path(directory) / "custom route.yaml"
            snapshot = Path(directory) / "world_used.yaml"
            cmd = [sys.executable, str(root / "scripts/world-info.py"), "--world", str(world),
                   "--waypoints", str(route), "--write-world", str(snapshot), "--shell"]
            route.write_text("mission: {takeoff_alt: 2.0, corners: [[0.8, 0.0], [1.0, 0.8]]}")
            subprocess.run(cmd, check=True, capture_output=True)
            used = yaml.safe_load(snapshot.read_text(encoding="utf-8"))
            self.assertEqual(used["mission"]["corners"], [[0.8, 0., 2.], [1., .8, 2.]])
            self.assertEqual(used["mission"]["laps"], 1)
            self.assertEqual({k: v for k, v in used.items() if k != "mission"},
                             {k: v for k, v in base.items() if k != "mission"})

            route.write_text("mission: {takeoff_alt: 2.0, corners: [[0.8, 0.0, 3.0]]}")
            failed = subprocess.run(cmd, capture_output=True, text=True)
            self.assertEqual(failed.returncode, 2)
            self.assertIn("same height", failed.stderr)
            self.assertEqual(yaml.safe_load(snapshot.read_text(encoding="utf-8")), used)

    def test_active_profile_inflates_one_axial_cell(self):
        config = Path(__file__).resolve().parents[1] / "hku_super/config/super_planner_sitl_2ms.yaml"
        rog = yaml.safe_load(config.read_text(encoding="utf-8"))["rog_map"]
        self.assertEqual(rog["inflation_resolution"], 0.10)
        self.assertEqual(rog["inflation_step"], 1)
        self.assertIs(rog["one_step_diagonals"], False)

    def load_test_world(self, name):
        template = yaml.safe_load(Path(_paths.world()).read_text(encoding="utf-8"))
        path = Path(_paths.world(name))
        world = yaml.safe_load(path.read_text(encoding="utf-8"))
        self.assertEqual(world, build_world(template, name))
        return world

    def assert_lane_geometry(self, world):
        inflated = copy.deepcopy(world)
        half_side = world["pillar_geometry"]["box_half_side_m"]
        outer = math.sqrt(2.0) * half_side
        positions = np.array([[p["x"], p["y"]] for p in world["pillars"]])
        lengths = np.linalg.norm(positions[:, None, :] - positions[None, :, :], axis=2)
        np.fill_diagonal(lengths, np.inf)
        self.assertGreaterEqual(float(lengths.min()), 2.0 * outer + .02)
        cells = {tuple(math.floor(coord) for coord in xy) for xy in positions}
        self.assertEqual(len(cells), len(positions))
        for pillar in inflated["pillars"]:
            # 外接圆覆盖随机转角的整个方柱。半个网格对角线覆盖节点间的偏移。
            pillar["r"] = max(pillar["r"], outer)
        points = np.vstack(((world["pad"]["x"], world["pad"]["y"]),
                            [point[:2] for point in world["mission"]["corners"]]))
        # 这些留出直通航道的旧地图沿用生成时的 0.54 m 净空验算，补偿 BFS 内置膨胀。
        bounded_radius = 0.24 + (0.30 - INFLATION) + math.sqrt(2.0) * CELL / 2.0
        for a, b in zip(points, points[1:]):
            with self.subTest(a=a, b=b):
                lane = min(point_seg_dist(xy, a, b) - outer for xy in positions)
                self.assertGreaterEqual(lane, world["v2"]["minimum_route_half_width_m"])
                self.assertTrue(bfs_reachable(inflated, a, b, bounded_radius)[0])

    def test_straight_corridor_has_one_real_long_leg(self):
        world = self.load_test_world("corridor8x100.yaml")
        start, end = world["mission"]["corners"]
        self.assertEqual(math.dist(start, end), 100.0)
        self.assertEqual(start[2], 2.0)
        self.assertGreater(world["v2"]["minimum_route_half_width_m"], 1.8)
        self.assert_lane_geometry(world)

    def test_rectangle_keeps_dense_forest_away_from_a_closed_lane(self):
        world = self.load_test_world("forest_rect14x10.yaml")
        points = world["mission"]["corners"]
        self.assertEqual(points[0], points[-1])
        self.assertEqual([math.dist(a, b) for a, b in zip(points, points[1:])], [14., 10., 14., 10.])
        self.assertGreater(len(world["pillars"]), 400)
        self.assert_lane_geometry(world)

    def test_hexagon_keeps_dense_forest_away_from_a_closed_lane(self):
        world = self.load_test_world("forest_hex20_route.yaml")
        points = world["mission"]["corners"]
        self.assertEqual(points[0], points[-1])
        self.assertEqual(len(points), 7)
        np.testing.assert_allclose([math.dist(a, b) for a, b in zip(points, points[1:])], np.full(6, 10.))
        self.assertGreater(len(world["pillars"]), 350)
        self.assert_lane_geometry(world)

    def test_flight_lidar_sees_short_square_caps_on_all_maps(self):
        rays, _, _ = load_pattern(_paths.MID360_PATTERN, n=20000)
        body = np.array([[0., -1., 0.], [1., 0., 0.], [0., 0., 1.]])
        stations = ((0., 50.), (7.5, .5), (7.5, 4.33))
        for name, xy in zip(WORLD_NAMES, stations):
            with self.subTest(world=name):
                config = self.load_test_world(name)
                world = World.load(_paths.world(name))
                short = world.obbs[world.obbs[:, 5] < 1.9]
                self.assertGreater(len(set(short[:, 5])), 30)
                self.assertGreater(len(set(world.pillars[:, 2])), 1)
                mount = config["sensor"]["mount"]
                origin = np.array([*xy, 2.]) + body @ np.array([mount[k] for k in ("x", "y", "z")])
                points, _ = cast(origin, body @ make_mount_rotation(mount), rays, world, flat=True)
                levels = points[:, 2] * 100.0
                caps = points[(levels >= 54.) & (levels <= 189.) & (np.abs(levels - np.rint(levels)) < 1e-3)]
                dx = caps[:, 0, None] - short[:, 0]
                dy = caps[:, 1, None] - short[:, 1]
                dz = caps[:, 2, None] - short[:, 5]
                hit = (np.hypot(dx, dy) <= math.sqrt(2.0) * short[:, 2] + 1e-6) & (np.abs(dz) < 1e-5)
                self.assertTrue(hit.any())

    def segment_radii(self, world):
        radii = []
        section_sizes = []
        for pillar in world["pillars"]:
            previous_z = 0.0
            previous_size = None
            sizes = set()
            for section in pillar["segments"]:
                self.assertEqual(section["z0"], previous_z)
                self.assertEqual(section["z1"] - section["z0"], 0.5)
                previous_z = section["z1"]
                dimensions = section["half_x"], section["half_y"]
                self.assertNotEqual(dimensions, previous_size)
                sizes.add(dimensions)
                previous_size = dimensions
            self.assertEqual(pillar["z1"], previous_z)
            self.assertLess(previous_z, world["arena"]["ceiling_z"])
            self.assertTrue(all(size in (0.075, 0.125) for dimensions in sizes for size in dimensions))
            self.assertGreater(len(sizes), 1)
            section_sizes.append(np.array(sorted(sizes)))
            radii.append(max(math.hypot(*radius) for radius in sizes))
        positions = np.array([[p["x"], p["y"]] for p in world["pillars"]])
        radius = np.asarray(radii)
        delta = positions[None, :, :] - positions[:, None, :]
        separation = np.linalg.norm(delta, axis=2)
        np.fill_diagonal(separation, np.inf)
        close_pairs = np.argwhere(np.triu(separation - radius[:, None] - radius[None, :] < .02, k=1))
        angles = np.deg2rad([p["yaw_deg"] for p in world["pillars"]])
        for i, j in close_pairs:
            direction = math.atan2(delta[i, j, 1], delta[i, j, 0])
            supports = []
            for index in (i, j):
                angle = direction - angles[index]
                axis = np.abs([math.cos(angle), math.sin(angle)])
                supports.append(float(np.max(section_sizes[index] @ axis)))
            self.assertGreaterEqual(separation[i, j] - sum(supports), .02 - 1e-9)
        return radius

    def test_straight_segment_variant_changes_only_pillar_profiles(self):
        old = self.load_test_world("corridor8x100.yaml")
        new = self.load_test_world(STRAIGHT_FEATURES_WORLD)
        self.assertEqual(old["arena"], new["arena"])
        self.assertEqual(old["mission"], new["mission"])
        positions = lambda w: [(p["x"], p["y"], p["yaw_deg"]) for p in w["pillars"]]
        self.assertEqual(positions(old), positions(new))
        radius = self.segment_radii(new)
        x = np.array([p["x"] for p in new["pillars"]])
        self.assertGreaterEqual(float((np.abs(x) - radius).min()),
                                new["v2"]["minimum_route_half_width_m"])

    def test_avoidance_worlds_have_true_blockers_and_alternate_paths(self):
        for name in AVOIDANCE_LAYOUTS:
            with self.subTest(world=name):
                world = self.load_test_world(name)
                self.segment_radii(world)
                trunk = world["pillars"]
                keepout = set(map(tuple, world["v2"]["keepout_cells_empty"]))
                self.assertFalse(any((math.floor(p["x"]), math.floor(p["y"])) in keepout for p in trunk))
                self.assertNotIn("minimum_route_half_width_m", world["v2"])
                report = avoidance_geometry(world)
                self.assertTrue(report["route_connected"])
                self.assertEqual(report["local_disconnected_legs"], [])
                self.assertGreaterEqual(len(report["blocked_ring_legs"]), 3)
                self.assertGreaterEqual(len(report["alternate_ring_legs"]), 2)

    def test_custom_seed_resampling_is_bounded_and_reproducible(self):
        template = yaml.safe_load(Path(_paths.world()).read_text(encoding="utf-8"))
        name = "forest_hex20_avoid.yaml"
        seed = 42
        with self.assertRaisesRegex(ValueError, "in 1 attempts"):
            select_seeded_world(template, name, seed, 1)
        first = select_seeded_world(template, name, seed, 256)
        second = select_seeded_world(template, name, seed, 256)
        self.assertEqual(first["v2"]["requested_seed"], seed)
        self.assertNotEqual(first["v2"]["seed"], AVOIDANCE_LAYOUTS[name][0])
        self.assertGreater(first["v2"]["seed_attempt"], 1)
        self.assertLessEqual(first["v2"]["seed_attempt"], 256)
        self.assertEqual(first["v2"]["geometry_checks"], avoidance_geometry(first))
        with tempfile.TemporaryDirectory() as d:
            path = Path(d) / f"forest_hex20_avoid_seed{seed}.yaml"
            path.write_text(render_world(first), encoding="utf-8")
            self.assertEqual(path.read_text(encoding="utf-8"), render_world(second))

    def assert_dense_cells(self, world, columns=range(-12, 12), rows=range(-12, 12)):
        kept_empty = set(map(tuple, world["v2"]["keepout_cells_empty"]))
        candidates = {(i, j) for i in columns for j in rows} - kept_empty
        actual = [(math.floor(p["x"]), math.floor(p["y"])) for p in world["pillars"]]
        self.assertEqual(len(actual), len(candidates))
        self.assertEqual(set(actual), candidates)
        self.assertEqual(world["v2"]["eligible_cells"], len(candidates))
        self.assertNotIn("minimum_route_half_width_m", world["v2"])
        self.assertNotIn("cell_keep_probability", world["v2"])
        self.assertTrue(all(p["z1"] >= 2.5 for p in world["pillars"]))
        self.segment_radii(world)

    def test_dense_preserves_every_eligible_cell_and_blocks_direct_legs(self):
        for name, expected in (("forest_hex20_dense.yaml", 513), ("forest_rect14x10_dense.yaml", 531)):
            with self.subTest(world=name):
                world = self.load_test_world(name)
                self.assert_dense_cells(world)
                self.assertEqual(len(world["pillars"]), expected)
                self.assertGreaterEqual(len(avoidance_geometry(world)["blocked_ring_legs"]), 3)

    def test_straight_dense_fills_center_cells_and_has_a_bypass(self):
        open_world = self.load_test_world("corridor8x100.yaml")
        world = self.load_test_world(STRAIGHT_DENSE_WORLD)
        for field in ("arena", "mission", "sensor"):
            self.assertEqual(world[field], open_world[field])
        self.assert_dense_cells(world, columns=range(-4, 4), rows=range(-1, 105))
        self.assertEqual(len(world["pillars"]), 824)
        # Keep the stricter synthetic connectivity check regardless of runtime inflation.
        report = avoidance_geometry(world, dense_clearance=0.30)
        self.assertTrue(report["route_connected"])
        self.assertEqual(report["local_disconnected_legs"], [])
        self.assertEqual(report["blocked_ring_legs"], [2])

    def test_dense_uses_requested_seed_without_retry_or_clearing_cells(self):
        template = yaml.safe_load(Path(_paths.world()).read_text(encoding="utf-8"))
        name = "forest_hex20_dense.yaml"
        world = select_seeded_world(template, name, seed=42, max_attempts=1)
        self.assertEqual(world["v2"]["seed"], 42)
        self.assert_dense_cells(world)
        self.assertEqual(world, build_world(template, name, seed=42))


if __name__ == "__main__":
    unittest.main()
