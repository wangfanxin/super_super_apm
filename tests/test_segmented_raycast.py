"""Check LiDAR returns from segmented rectangular obstacles."""

from pathlib import Path
import math
import sys
import tempfile
import unittest

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "sim" / "src"))
import raycast


class SegmentedRaycastTest(unittest.TestCase):
    def load_world(self, *, yaw=0.0, split=0.5):
        world = {
            "arena": {"floor_z": -10, "ceiling_z": None},
            "pillar_geometry": {"z_split": 0.7},
            "pillars": [
                {"x": 2, "y": 0, "r": 0.3, "yaw_deg": yaw, "segments": [
                    {"z0": 0, "z1": 0.5, "half_x": 0.1, "half_y": 0.15},
                    {"z0": split, "z1": 1, "half_x": 0.15, "half_y": 0.1},
                ]},
                {"x": 3.0, "y": 2, "r": 0.1, "z1": 1.0, "yaw_deg": 30},
            ],
        }
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "world.yaml"
            path.write_text(yaml.safe_dump(world), encoding="utf-8")
            return raycast.World.load(path)

    def assert_hits(self, world, origins, rays, expected):
        origins = np.asarray(origins)
        rays = np.asarray(rays)
        attitude = np.eye(3)
        for flat in (True, False):
            _, _, ranges = raycast.cast(origins, attitude, rays, world, return_full=True, flat=flat)
            np.testing.assert_allclose(ranges, expected, atol=1e-6)
        reference = raycast.brute_force(origins, attitude, rays, world)
        np.testing.assert_allclose(reference, expected, atol=1e-6)

    def test_layer_sides_and_exposed_step(self):
        world = self.load_world()
        self.assertEqual(len(world.raw_pillars), 2)
        self.assertEqual(len(world.trunks), 1)
        self.assertEqual(len(world.obbs), 1)
        self.assertEqual(len(world.rect_prisms), 2)
        self.assert_hits(
            world,
            [(0, 0, 0.25), (0, 0, 0.75), (0, 0.13, 0.25), (0, 0.13, 0.75), (2, 0.13, 1.5)],
            [(0, 0)] * 4 + [(0, -math.pi / 2)],
            [1.9, 1.85, 1.9, np.inf, 1.0],
        )

    def test_shared_yaw_rotates_both_cross_sections(self):
        world = self.load_world(yaw=90)
        self.assert_hits(
            world,
            [(0, 0, 0.25), (0, 0, 0.75), (0, 0.13, 0.25), (0, 0.13, 0.75)],
            [(0, 0)] * 4,
            [1.85, 1.9, np.inf, 1.9],
        )

    def test_flat_culling_preserves_moving_scan_hits_and_earlier_plane_hits(self):
        world = self.load_world(yaw=34)
        world.ceiling_z = 1.5
        rng = np.random.default_rng(404)
        count = 1500
        times = np.linspace(0., 1., count)
        origins = np.column_stack((.23 * times, .27 - .65 * times, .15 + 1.1 * times))
        angles = rng.uniform([-.8, -.6], [1.4, .6], size=(count, 2))
        attitude = np.stack([raycast.rpy_to_R(.1, -.34 + .6 * t, .05 + .11 * t) for t in times])
        _, _, flat = raycast.cast(origins, attitude, angles, world, return_full=True, flat=True)
        _, _, exact = raycast.cast(origins, attitude, angles, world, return_full=True, flat=False)
        np.testing.assert_array_equal(np.isfinite(flat), np.isfinite(exact))
        np.testing.assert_allclose(flat, exact, atol=5e-5)

        # Repeated geometry is equivalent, but takes the dense height-band path.
        world.rect_prisms = np.tile(world.rect_prisms, (260, 1))
        _, _, banded = raycast.cast(origins, attitude, angles, world, return_full=True, flat=True)
        np.testing.assert_array_equal(banded, flat)

    def test_discontinuous_segments_are_invalid(self):
        with self.assertRaisesRegex(ValueError, "pillar 0.*contiguous heights"):
            self.load_world(split=0.6)


if __name__ == "__main__":
    unittest.main()
