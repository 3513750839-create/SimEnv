#!/usr/bin/env python3

import pathlib
import unittest

import yaml


CONFIG_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "config"
    / "global_costmap.yaml"
)


class GlobalCostmapConfigTest(unittest.TestCase):
    def test_uses_v1_edge_static_and_inflation_layers_with_height_map(self):
        config = yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))
        self.assertEqual("map", config["global_frame"])
        self.assertEqual("base", config["robot_base_frame"])
        self.assertTrue(config["track_unknown_space"])
        self.assertEqual(30.0, config["width"])
        self.assertEqual(40.5, config["height"])
        self.assertEqual(-15.0, config["origin_x"])
        self.assertEqual(-4.0, config["origin_y"])
        self.assertEqual(
            [
                {"name": "static_layer", "type": "costmap_2d::StaticLayer"},
                {
                    "name": "elevation_edge_layer",
                    "type": "competition_slam/ElevationEdgeLayer",
                },
                {"name": "inflation_layer", "type": "costmap_2d::InflationLayer"},
            ],
            config["plugins"],
        )
        self.assertEqual(
            "/competition_slam/floor_0/edge_layer",
            config["elevation_edge_layer"]["edge_topic"],
        )
        self.assertEqual(
            "/competition_slam/global_costmap_map",
            config["static_layer"]["map_topic"],
        )
        self.assertGreater(config["inflation_layer"]["inflation_radius"], 0.0)

    def test_uses_scan_double_cylinder_convex_hull(self):
        config = yaml.safe_load(CONFIG_PATH.read_text(encoding="utf-8"))
        footprint = config["footprint"]
        self.assertNotIn("robot_radius", config)
        self.assertEqual(0.0, config["footprint_padding"])
        self.assertAlmostEqual(-0.32, min(point[0] for point in footprint), places=6)
        self.assertAlmostEqual(0.32, max(point[0] for point in footprint), places=6)
        self.assertAlmostEqual(-0.17, min(point[1] for point in footprint), places=6)
        self.assertAlmostEqual(0.17, max(point[1] for point in footprint), places=6)


if __name__ == "__main__":
    unittest.main()
