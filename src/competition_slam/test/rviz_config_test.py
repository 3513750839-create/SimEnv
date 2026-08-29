#!/usr/bin/env python3

from pathlib import Path
import unittest

import yaml


CONFIG_PATH = (
    Path(__file__).resolve().parents[1]
    / "config"
    / "competition_mapping.rviz"
)


class RvizConfigTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        with CONFIG_PATH.open("r", encoding="utf-8") as stream:
            cls.config = yaml.safe_load(stream)
        cls.manager = cls.config["Visualization Manager"]
        cls.displays = {}
        for display in cls.manager["Displays"]:
            cls.displays.setdefault(display["Class"], display)

    def test_uses_fast_lio_odom_as_fixed_frame(self):
        self.assertEqual("map", self.manager["Global Options"]["Fixed Frame"])

    def test_camera_starts_in_global_top_down_view(self):
        current_view = self.manager["Views"]["Current"]
        self.assertEqual("map", current_view["Target Frame"])
        self.assertEqual("rviz/TopDownOrtho", current_view["Class"])
        self.assertAlmostEqual(-0.0, current_view["X"], delta=0.5)
        self.assertAlmostEqual(16.25, current_view["Y"], delta=0.5)
        self.assertGreaterEqual(current_view["Scale"], 38.0)

    def test_enables_fast_lio_3d_displays_without_2d_cartographer_displays(self):
        expected_classes = {
            "rviz/PointCloud2",
            "rviz/Map",
            "rviz/RobotModel",
            "rviz/TF",
            "rviz/Path",
        }
        self.assertTrue(expected_classes <= self.displays.keys())
        for display_class in expected_classes:
            self.assertTrue(self.displays[display_class]["Enabled"])
        self.assertNotIn("rviz/LaserScan", self.displays)

    def test_uses_the_pipeline_topics(self):
        pointcloud_displays = [
            display
            for display in self.manager["Displays"]
            if display.get("Class") == "rviz/PointCloud2"
            and display.get("Enabled")
        ]
        topics = {display["Topic"] for display in pointcloud_displays}
        self.assertEqual({"/competition_slam/local_elevation/map"}, topics)
        self.assertEqual(
            "/competition_slam/floor_0/costmap_display",
            self.displays["rviz/Map"]["Topic"],
        )
        self.assertNotIn(
            "/competition_slam/fastlio/cloud_registered", topics
        )
        self.assertTrue(
            all(display["Decay Time"] == 0 for display in pointcloud_displays)
        )
        elevation = next(
            display for display in pointcloud_displays
            if display["Topic"] == "/competition_slam/local_elevation/map"
        )
        self.assertFalse(elevation["Autocompute Value Bounds"]["Value"])
        self.assertAlmostEqual(
            -0.7, elevation["Autocompute Value Bounds"]["Min Value"]
        )
        self.assertAlmostEqual(
            7.6, elevation["Autocompute Value Bounds"]["Max Value"]
        )
        self.assertEqual("intensity", elevation["Channel Name"])
        self.assertEqual("Spheres", elevation["Style"])
        self.assertEqual(
            "/competition_slam/fastlio/corrected_path",
            self.displays["rviz/Path"]["Topic"],
        )
        costmap_topics = {
            "/competition_slam/floor_0/costmap_display",
            "/competition_slam/floor_1/costmap_display",
            "/competition_slam/floor_2/costmap_display",
        }
        costmap_displays = [
            display
            for display in self.manager["Displays"]
            if display.get("Topic") in costmap_topics
        ]
        # 每层有一个白色底层和一个 costmap 前景层；前景层保留 costmap 配色，
        # 底层只用于让代价 0（透明）显示为白色。
        self.assertEqual(6, len(costmap_displays))
        self.assertTrue(all(display["Enabled"] for display in costmap_displays))
        self.assertEqual(
            3,
            sum(display.get("Color Scheme") == "costmap" for display in costmap_displays),
        )

    def test_shows_global_double_cylinder_footprint(self):
        marker = next(
            display
            for display in self.manager["Displays"]
            if display.get("Marker Topic")
            == "/competition_navigation/global_double_cylinder_footprint"
        )
        self.assertEqual("rviz/Marker", marker["Class"])
        self.assertTrue(marker["Enabled"])


if __name__ == "__main__":
    unittest.main()
