#!/usr/bin/env python3

import pathlib
import unittest
import xml.etree.ElementTree as ET


LAUNCH_PATH = (
    pathlib.Path(__file__).resolve().parents[1]
    / "launch"
    / "mapping.launch"
)
FAST_LIO_LAUNCH_PATH = LAUNCH_PATH.with_name("fast_lio.launch")
TRUTH_LAUNCH_PATH = LAUNCH_PATH.with_name("truth_mapping.launch")
BRIDGE_NODE_PATH = LAUNCH_PATH.parents[1] / "src" / "livox_message_bridge_node.cpp"


class MappingLaunchTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.root = ET.parse(str(LAUNCH_PATH)).getroot()

    def test_forces_simulation_time(self):
        parameters = {
            item.attrib.get("name"): item.attrib.get("value")
            for item in self.root.findall("param")
        }
        self.assertEqual("true", parameters.get("/use_sim_time"))

    def test_starts_fast_lio_frontend_without_cartographer_or_old_height_filter(self):
        nodes = self.root.findall("node")
        node_types = {node.attrib.get("type") for node in nodes}
        self.assertIn("livox_message_bridge_node", node_types)
        self.assertIn("local_elevation_map_node", node_types)
        self.assertIn("pointcloud_to_laserscan_node", node_types)
        self.assertIn("floor_scan_frame_node", node_types)
        self.assertIn("scan_occupancy_map_node", node_types)
        self.assertIn("odometry_path_node", node_types)
        self.assertNotIn("global_height_filter_map_node", node_types)
        self.assertNotIn("horizontal_slice_node", node_types)
        self.assertNotIn("static_transform_publisher", node_types)
        self.assertNotIn("start_cartographer_when_fastlio_ready.py", node_types)

    def test_corrected_path_uses_odom_and_raw_path_is_disabled(self):
        include = self.root.find(
            "./include[@file='$(find competition_slam)/launch/fast_lio.launch']"
        )
        include_args = {
            item.attrib["name"]: item.attrib.get("value")
            for item in include.findall("arg")
        }
        self.assertEqual("false", include_args["enable_raw_path"])
        node = self.root.find("./node[@type='odometry_path_node']")
        parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in node.findall("param")
        }
        self.assertEqual(
            "/competition_slam/fastlio/odometry", parameters["input_topic"]
        )
        self.assertEqual(
            "/competition_slam/fastlio/corrected_path",
            parameters["output_topic"],
        )
        self.assertEqual("odom", parameters["target_frame"])

    def test_disables_global_voxel_map_and_local_map_uses_livox_only(self):
        fast_lio_root = ET.parse(str(FAST_LIO_LAUNCH_PATH)).getroot()
        include = self.root.find(
            "./include[@file='$(find competition_slam)/launch/fast_lio.launch']"
        )
        self.assertIsNotNone(include)
        self.assertEqual(
            "false",
            next(
                item.attrib["value"]
                for item in include.findall("arg")
                if item.attrib.get("name") == "enable_voxel_map"
            ),
        )
        local_node = self.root.find(
            "./node[@type='local_elevation_map_node']"
        )
        local_parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in local_node.findall("param")
        }
        self.assertEqual("/competition_slam/livox_points",
                         local_parameters["lidar_topic"])
        self.assertEqual("", local_parameters["map_topic"])
        self.assertNotIn("depth_topic", local_parameters)

    def test_edge_detector_uses_v1_density_and_temporal_parameters(self):
        node = self.root.find("./node[@type='elevation_edge_detector_node']")
        self.assertIsNotNone(node)
        parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in node.findall("param")
        }
        self.assertEqual(
            "/competition_slam/local_elevation/map",
            parameters["input_topic"],
        )
        self.assertEqual("0.03", parameters["resolution"])
        self.assertEqual("5", parameters["ground_history_frames"])
        self.assertEqual("3", parameters["ground_confirm_hits"])
        self.assertEqual("0.30", parameters["min_edge_length"])
        self.assertEqual("0.30", parameters["unknown_depth"])
        self.assertEqual("0.30", parameters["density_window"])
        self.assertEqual("0.55", parameters["min_ground_coverage"])
        self.assertEqual("0.20", parameters["map_border_ignore"])
        self.assertEqual("3", parameters["edge_confirm_frames"])

    def test_starts_official_laser_scan_height_filter(self):
        node = self.root.find(
            "./node[@type='pointcloud_to_laserscan_node']"
        )
        self.assertIsNotNone(node)
        parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in node.findall("param")
        }
        self.assertEqual(
            "/competition_slam/fastlio/cloud_registered",
            node.find("./remap[@from='cloud_in']").attrib["to"],
        )
        self.assertEqual("/competition_slam/scan",
                         node.find("./remap[@from='scan']").attrib["to"])
        self.assertEqual("0.13", parameters["min_height"])
        self.assertEqual("0.80", parameters["max_height"])
        self.assertEqual("competition_floor_scan", parameters["target_frame"])
        self.assertEqual("0.004363323", parameters["angle_increment"])
        self.assertEqual("0.10", parameters["range_min"])
        self.assertEqual("true", parameters["use_inf"])

        visibility = self.root.find(
            "./node[@name='livox_visibility_pointcloud_to_laserscan']"
        )
        self.assertIsNotNone(visibility)
        visibility_parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in visibility.findall("param")
        }
        self.assertEqual(
            "/competition_slam/fastlio/cloud_registered",
            visibility.find("./remap[@from='cloud_in']").attrib["to"],
        )
        self.assertEqual(
            "/competition_slam/visibility_scan",
            visibility.find("./remap[@from='scan']").attrib["to"],
        )
        self.assertEqual("-0.05", visibility_parameters["min_height"])
        self.assertEqual("0.08", visibility_parameters["max_height"])
        self.assertEqual("20.0", visibility_parameters["range_max"])

    def test_scan_occupancy_map_uses_scan_and_map_frame(self):
        node = self.root.find("./node[@type='scan_occupancy_map_node']")
        self.assertIsNotNone(node)
        parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in node.findall("param")
        }
        self.assertEqual("/competition_slam/scan", parameters["input_topic"])
        self.assertEqual(
            "/competition_slam/visibility_scan",
            parameters["visibility_input_topic"],
        )
        self.assertEqual("0.20", parameters["visibility_max_age"])
        self.assertEqual("/competition_slam/global_height_map",
                         parameters["output_topic"])
        # 全局高度滤波地图和楼层边缘层统一写入建筑 map 坐标系。
        self.assertEqual("map", parameters["target_frame"])
        self.assertEqual("0.03", parameters["resolution"])
        self.assertEqual("false", parameters["force_free_rectangle_1_enabled"])
        self.assertEqual("-2.5", parameters["force_free_rectangle_1_minimum_x"])
        self.assertEqual("2.25", parameters["force_free_rectangle_1_maximum_x"])
        self.assertEqual("-2.8", parameters["force_free_rectangle_1_minimum_y"])
        self.assertEqual("-0.5", parameters["force_free_rectangle_1_maximum_y"])
        self.assertEqual("false", parameters["force_free_rectangle_2_enabled"])
        self.assertEqual("-0.5", parameters["force_free_rectangle_2_minimum_x"])
        self.assertEqual("0.5", parameters["force_free_rectangle_2_maximum_x"])
        self.assertEqual("-0.5", parameters["force_free_rectangle_2_minimum_y"])
        self.assertEqual("0.5", parameters["force_free_rectangle_2_maximum_y"])

    def test_truth_scan_occupancy_map_uses_same_forced_free_rectangles(self):
        root = ET.parse(str(TRUTH_LAUNCH_PATH)).getroot()
        node = root.find("./node[@type='scan_occupancy_map_node']")
        self.assertIsNotNone(node)
        parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in node.findall("param")
        }
        self.assertEqual("false", parameters["force_free_rectangle_1_enabled"])
        self.assertEqual("false", parameters["force_free_rectangle_2_enabled"])
        self.assertEqual("-2.5", parameters["force_free_rectangle_1_minimum_x"])
        self.assertEqual("2.25", parameters["force_free_rectangle_1_maximum_x"])
        self.assertEqual("-2.8", parameters["force_free_rectangle_1_minimum_y"])
        self.assertEqual("-0.5", parameters["force_free_rectangle_1_maximum_y"])
        self.assertEqual("-0.5", parameters["force_free_rectangle_2_minimum_x"])
        self.assertEqual("0.5", parameters["force_free_rectangle_2_maximum_x"])
        self.assertEqual("-0.5", parameters["force_free_rectangle_2_minimum_y"])
        self.assertEqual("0.5", parameters["force_free_rectangle_2_maximum_y"])

    def test_height_filter_frame_is_floor_referenced_at_lidar_origin(self):
        node = self.root.find("./node[@type='floor_scan_frame_node']")
        self.assertIsNotNone(node)
        parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in node.findall("param")
        }
        self.assertEqual("odom", parameters["odom_frame"])
        self.assertEqual(
            "/competition_slam/fastlio/odometry",
            parameters["odometry_topic"],
        )
        self.assertEqual("base", parameters["base_frame"])
        self.assertEqual("laser_livox", parameters["sensor_frame"])
        self.assertEqual("competition_floor_scan", parameters["output_frame"])
        self.assertEqual("0.0", parameters["floor_z"])

    def test_starts_robot_local_elevation_map_from_lidar_and_fast_lio(self):
        node = self.root.find("./node[@type='local_elevation_map_node']")
        self.assertIsNotNone(node)
        parameters = {
            parameter.attrib["name"]: parameter.attrib.get("value")
            for parameter in node.findall("param")
        }
        self.assertEqual("/competition_slam/livox_points",
                         parameters["lidar_topic"])
        self.assertEqual("", parameters["map_topic"])
        self.assertNotIn("depth_topic", parameters)
        self.assertEqual(
            "/competition_slam/local_elevation/map",
            parameters["output_topic"],
        )
        self.assertEqual("-1.5", parameters["minimum_x"])
        self.assertEqual("3.5", parameters["maximum_x"])
        self.assertEqual("-2.5", parameters["minimum_y"])
        self.assertEqual("2.5", parameters["maximum_y"])
        self.assertEqual("0.03", parameters["resolution"])
        self.assertEqual("0.03", parameters["accumulation_voxel_size"])
        self.assertEqual("250000", parameters["maximum_accumulated_voxels"])
        self.assertEqual("0.1", parameters["minimum_sensor_range"])

    def test_requires_stable_imu_samples_before_leveling(self):
        fast_lio_launch = self.root.find(
            "./include[@file='$(find competition_slam)/launch/fast_lio.launch']"
        )
        self.assertIsNotNone(fast_lio_launch)
        fast_lio_root = ET.parse(
            LAUNCH_PATH.parent / "fast_lio.launch"
        ).getroot()
        adapter = fast_lio_root.find(
            ".//node[@type='odometry_frame_adapter_node']"
        )
        self.assertIsNotNone(adapter)
        parameters = {
            parameter.attrib["name"]: parameter.attrib.get("value")
            for parameter in adapter.findall("param")
        }
        self.assertEqual("100", parameters["required_stationary_imu_samples"])
        self.assertEqual("0.4", parameters["stationary_joint_tolerance"])
        self.assertEqual("0.1", parameters["stationary_maximum_joint_speed"])
        self.assertEqual("true", parameters["stationary_pose_hold_enabled"])
        self.assertEqual(
            "/competition_slam/fastlio/leveling_ready",
            parameters["leveling_ready_topic"],
        )

        includes = {
            pathlib.Path(item.attrib["file"]).name
            for item in self.root.findall("include")
        }
        self.assertEqual(
            {
                "fast_lio.launch",
                "global_costmap.launch",
                "explore.launch",
            },
            includes,
        )

    def test_starts_bounded_voxel_map_in_odom(self):
        fast_lio_root = ET.parse(str(FAST_LIO_LAUNCH_PATH)).getroot()
        accumulator = fast_lio_root.find(
            ".//node[@type='voxel_map_accumulator_node']"
        )
        self.assertIsNotNone(accumulator)
        parameters = {
            parameter.attrib["name"]: parameter.attrib.get("value")
            for parameter in accumulator.findall("param")
        }
        self.assertEqual("/competition_slam/fastlio/cloud_registered",
                         parameters["input_topic"])
        self.assertEqual("/competition_slam/fastlio/map",
                         parameters["output_topic"])
        self.assertEqual("$(arg odom_frame)", parameters["output_frame"])
        self.assertEqual("0.05", parameters["voxel_size"])
        self.assertEqual("1.0", parameters["publish_period"])
        self.assertEqual("750000", parameters["maximum_voxels"])
        self.assertEqual("0.1", parameters["scan_duration"])

    def test_bridge_uses_single_motion_compensated_scan_frame(self):
        bridge = self.root.find("./node[@type='livox_message_bridge_node']")
        self.assertIsNotNone(bridge)
        parameters = {
            parameter.attrib["name"]: parameter.attrib.get("value")
            for parameter in bridge.findall("param")
        }
        self.assertEqual("1", parameters["accumulation_frames"])

    def test_uses_robot_models_real_base_frame_without_tf_alias(self):
        fast_lio_root = ET.parse(str(FAST_LIO_LAUNCH_PATH)).getroot()
        base_arg = next(
            item for item in fast_lio_root.findall("arg")
            if item.attrib.get("name") == "base_frame"
        )
        self.assertEqual("base", base_arg.attrib.get("default"))
        point_filter = next(
            item for item in fast_lio_root.iter("param")
            if item.attrib.get("name") == "point_filter_num"
        )
        self.assertEqual("1", point_filter.attrib.get("value"))

    def test_enforces_point_minimum_range(self):
        minimum_ranges = [
            parameter.attrib.get("value")
            for node in self.root.findall("node")
            for parameter in node.findall("param")
            if parameter.attrib.get("name") == "minimum_range"
        ]
        self.assertEqual(["0.1"], minimum_ranges)

    def test_bridge_uses_maximum_range(self):
        maximum_ranges = [
            parameter.attrib.get("value")
            for parameter in self.root.iter("param")
            if parameter.attrib.get("name") == "maximum_range"
        ]
        self.assertEqual(["$(arg maximum_range)"],
                         maximum_ranges)

    def test_bridge_publishes_fast_lio_pointcloud2_topic(self):
        output_parameters = [
            parameter.attrib.get("value")
            for parameter in self.root.iter("param")
            if parameter.attrib.get("name") == "pointcloud_output_topic"
        ]
        self.assertEqual(["/competition_slam/livox_points"], output_parameters)

    def test_bridge_uses_single_timed_scan_frame(self):
        values = [
            parameter.attrib.get("value")
            for parameter in self.root.iter("param")
            if parameter.attrib.get("name") == "accumulation_frames"
        ]
        self.assertEqual(["1"], values)

    def test_bridge_standalone_default_is_also_single_frame(self):
        source = BRIDGE_NODE_PATH.read_text(encoding="utf-8")
        self.assertIn(
            'param("accumulation_frames", accumulation_frames_, 1)',
            source,
        )
        self.assertIn("int accumulation_frames_ = 1;", source)

    def test_bridge_collects_two_seconds_of_imu_before_first_lidar_window(self):
        values = [
            parameter.attrib.get("value")
            for parameter in self.root.iter("param")
            if parameter.attrib.get("name") == "initial_warmup_frames"
        ]
        self.assertEqual(["20"], values)

    def test_truth_mapping_launch_overrides_pose_and_map_topics(self):
        root = ET.parse(str(TRUTH_LAUNCH_PATH)).getroot()
        self.assertEqual(
            "true",
            next(
                item.attrib.get("value")
                for item in root.findall("param")
                if item.attrib.get("name") == "/use_sim_time"
            ),
        )
        node = root.find("./node[@type='gazebo_truth_pose_mapping_node']")
        self.assertIsNotNone(node)
        parameters = {
            parameter.attrib["name"]: parameter.attrib.get("value")
            for parameter in node.findall("param")
        }
        self.assertEqual("$(arg truth_odom_topic)", parameters["truth_odom_topic"])
        self.assertEqual(
            "/competition_slam/fastlio/raw_odometry",
            parameters["fastlio_odometry_topic"],
        )
        self.assertEqual(
            "/competition_slam/fastlio/cloud_registered",
            parameters["cloud_topic"],
        )
        self.assertEqual(
            "/competition_slam/fastlio/filtered_cloud",
            parameters["corrected_cloud_topic"],
        )
        self.assertEqual(
            "$(arg override_odometry_topic)",
            parameters["override_odometry_topic"],
        )
        self.assertEqual(
            "$(arg override_map_topic)",
            parameters["override_map_topic"],
        )
        self.assertEqual("true", parameters["publish_alignment_tf"])
        self.assertEqual("1000", parameters["cache_size"])
        self.assertEqual("20", parameters["pending_cloud_limit"])
        self.assertEqual("false", parameters["self_filter_enabled"])
        self.assertEqual("-0.60", parameters["self_filter_minimum_x"])
        self.assertEqual("1.00", parameters["self_filter_maximum_x"])
        self.assertEqual("-0.80", parameters["self_filter_minimum_y"])
        self.assertEqual("0.80", parameters["self_filter_maximum_y"])
        self.assertEqual("-0.65", parameters["self_filter_minimum_z"])
        self.assertEqual("0.20", parameters["self_filter_maximum_z"])

        path_node = root.find("./node[@type='odometry_path_node']")
        self.assertIsNotNone(path_node)
        path_parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in path_node.findall("param")
        }
        self.assertEqual(
            "/competition_slam/fastlio/corrected_path",
            path_parameters["output_topic"],
        )
        self.assertEqual("odom", path_parameters["target_frame"])

    def test_truth_mapping_disables_old_pose_and_voxel_adapters(self):
        root = ET.parse(str(TRUTH_LAUNCH_PATH)).getroot()
        fast_lio_include = root.find(
            "./include[@file='$(find competition_slam)/launch/fast_lio.launch']"
        )
        self.assertIsNotNone(fast_lio_include)
        args = {
            item.attrib["name"]: item.attrib.get("value")
            for item in fast_lio_include.findall("arg")
        }
        self.assertEqual("false", args["enable_odometry_adapter"])
        self.assertEqual("false", args["enable_voxel_map"])
        self.assertEqual("false", args["enable_raw_path"])

    def test_truth_mapping_starts_local_elevation_map(self):
        root = ET.parse(str(TRUTH_LAUNCH_PATH)).getroot()
        node = root.find("./node[@type='local_elevation_map_node']")
        self.assertIsNotNone(node)
        parameters = {
            parameter.attrib["name"]: parameter.attrib.get("value")
            for parameter in node.findall("param")
        }
        self.assertEqual(
            "/competition_slam/fastlio/self_filtered_cloud",
            parameters["lidar_topic"],
        )
        self.assertEqual("", parameters["map_topic"])
        self.assertNotIn("depth_topic", parameters)
        self.assertEqual(
            "/competition_slam/fastlio/odometry",
            parameters["odometry_topic"],
        )
        self.assertEqual(
            "/competition_slam/local_elevation/map",
            parameters["output_topic"],
        )
        self.assertEqual("-1.5", parameters["minimum_x"])
        self.assertEqual("3.5", parameters["maximum_x"])
        self.assertEqual("-2.5", parameters["minimum_y"])
        self.assertEqual("2.5", parameters["maximum_y"])
        self.assertEqual("0.03", parameters["resolution"])
        self.assertEqual("0.03", parameters["accumulation_voxel_size"])
        self.assertEqual("250000", parameters["maximum_accumulated_voxels"])

    def test_truth_odometry_origin_matches_spawned_base_pose(self):
        root = ET.parse(str(TRUTH_LAUNCH_PATH)).getroot()
        arguments = {
            item.attrib["name"]: item.attrib.get("default")
            for item in root.findall("arg")
        }
        self.assertEqual("$(optenv COMPETITION_ROBOT_X 0.0)",
                         arguments["initial_base_x"])
        self.assertEqual("$(optenv COMPETITION_ROBOT_Y -3.2)",
                         arguments["initial_base_y"])
        self.assertEqual("$(optenv COMPETITION_ROBOT_Z 0.6)",
                         arguments["initial_base_z"])
        self.assertEqual("$(optenv COMPETITION_ROBOT_YAW 1.5708)",
                         arguments["initial_base_yaw"])
        self.assertEqual(
            "$(optenv COMPETITION_FLOOR_Z_IN_ODOM -0.6)",
            arguments["floor_z_in_odom"],
        )
        node = root.find("./node[@type='gazebo_truth_pose_mapping_node']")
        parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in node.findall("param")
        }
        self.assertEqual("true", parameters["rebase_truth_to_initial_base"])
        self.assertEqual("$(arg initial_base_x)", parameters["initial_base_x"])
        self.assertEqual("$(arg initial_base_y)", parameters["initial_base_y"])
        self.assertEqual("$(arg initial_base_z)", parameters["initial_base_z"])
        self.assertEqual("$(arg initial_base_yaw)", parameters["initial_base_yaw"])

        floor_node = root.find("./node[@type='floor_scan_frame_node']")
        floor_parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in floor_node.findall("param")
        }
        self.assertEqual(
            "$(arg floor_z_in_odom)", floor_parameters["floor_z"]
        )

    def test_truth_mapping_does_not_publish_global_map(self):
        root = ET.parse(str(TRUTH_LAUNCH_PATH)).getroot()
        node = root.find(
            "./node[@type='gazebo_truth_pose_mapping_node']"
        )
        parameters = {
            parameter.attrib["name"]: parameter.attrib.get("value")
            for parameter in node.findall("param")
        }
        self.assertEqual("false", parameters["publish_map"])

    def test_truth_mapping_starts_official_height_filter_and_scan_map(self):
        root = ET.parse(str(TRUTH_LAUNCH_PATH)).getroot()
        converter = root.find(
            "./node[@type='pointcloud_to_laserscan_node']"
        )
        self.assertIsNotNone(converter)
        converter_parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in converter.findall("param")
        }
        self.assertEqual(
            "/competition_slam/fastlio/self_filtered_cloud",
            converter.find("./remap[@from='cloud_in']").attrib["to"],
        )
        self.assertEqual(
            "competition_floor_scan", converter_parameters["target_frame"]
        )
        self.assertEqual("0.13", converter_parameters["min_height"])
        self.assertEqual("0.80", converter_parameters["max_height"])

        visibility = root.find(
            "./node[@name='livox_visibility_pointcloud_to_laserscan']"
        )
        self.assertIsNotNone(visibility)
        visibility_parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in visibility.findall("param")
        }
        self.assertEqual(
            "/competition_slam/fastlio/self_filtered_cloud",
            visibility.find("./remap[@from='cloud_in']").attrib["to"],
        )
        self.assertEqual("-0.05", visibility_parameters["min_height"])
        self.assertEqual("0.08", visibility_parameters["max_height"])

        occupancy = root.find("./node[@type='scan_occupancy_map_node']")
        self.assertIsNotNone(occupancy)
        occupancy_parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in occupancy.findall("param")
        }
        self.assertEqual(
            "/competition_slam/global_height_map",
            occupancy_parameters["output_topic"],
        )
        self.assertEqual("map", occupancy_parameters["target_frame"])
        self.assertEqual(
            "/competition_slam/visibility_scan",
            occupancy_parameters["visibility_input_topic"],
        )

    def test_truth_mapping_starts_urdf_self_filter_before_projection(self):
        root = ET.parse(str(TRUTH_LAUNCH_PATH)).getroot()
        node = root.find("./node[@type='robot_body_filter_node']")
        self.assertIsNotNone(node)
        parameters = {
            item.attrib["name"]: item.attrib.get("value")
            for item in node.findall("param")
        }
        self.assertEqual(
            "/competition_slam/fastlio/filtered_cloud",
            parameters["input_topic"],
        )
        self.assertEqual(
            "/competition_slam/fastlio/self_filtered_cloud",
            parameters["output_topic"],
        )
        chain = node.find("./rosparam[@param='filter_chain']")
        self.assertIsNotNone(chain)
        chain_text = "".join(chain.itertext())
        self.assertIn("robot_body_filter/RobotBodyFilterPointCloud2", chain_text)
        self.assertIn("do_contains_test: true", chain_text)
        self.assertIn("do_shadow_test: false", chain_text)
        self.assertIn("padding: 0.03", chain_text)

    def test_mapping_launch_includes_ros1_global_costmap(self):
        include = self.root.find(
            "./include[@file='$(find competition_slam)/launch/global_costmap.launch']"
        )
        self.assertIsNotNone(include)

    def test_truth_mapping_launch_includes_ros1_global_costmap(self):
        root = ET.parse(str(TRUTH_LAUNCH_PATH)).getroot()
        include = root.find(
            "./include[@file='$(find competition_slam)/launch/global_costmap.launch']"
        )
        self.assertIsNotNone(include)



if __name__ == "__main__":
    unittest.main()
