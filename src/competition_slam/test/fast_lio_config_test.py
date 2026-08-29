#!/usr/bin/env python3

from pathlib import Path

import yaml


CONFIG_PATH = (
    Path(__file__).resolve().parents[1] / "config" / "fast_lio_sim.yaml"
)


def main() -> None:
    with CONFIG_PATH.open("r", encoding="utf-8") as stream:
        config = yaml.safe_load(stream)

    assert config["common"]["lid_topic"] == "/competition_slam/livox"
    assert config["common"]["imu_topic"] == "/livox/imu"
    assert config["common"]["time_sync_en"] is False
    assert config["common"]["time_offset_lidar_to_imu"] == 0.0
    assert config["preprocess"]["blind"] == 0.1
    # Gazebo 整帧射线在同一仿真时刻采样；Fast-LIO 用固定周期推进
    # IMU 窗口，不伪造空间点顺序对应的采集时间。
    assert config["preprocess"]["lidar_type"] == 1
    assert config["preprocess"]["scan_line"] == 16
    assert config["preprocess"]["instant_scan_period"] == 0.001
    # Fast-LIO 保留自身初始 IMU 世界系；坐标适配器发布
    # odom -> fastlio_odom 对齐，避免倾斜 IMU 把二维地图带歪。
    assert config["frames"]["world_frame"] == "fastlio_odom"
    assert config["frames"]["body_frame"] == "livox_imu_link"
    assert config["publish"]["path_en"] is True
    assert config["publish"]["tf_en"] is False
    assert config["mapping"]["extrinsic_est_en"] is False
    assert config["mapping"]["bootstrap_scans"] == 8
    assert config["mapping"]["fov_degree"] == 360.0
    assert config["mapping"]["extrinsic_T"] == [0.011, 0.02329, -0.04412]
    assert config["mapping"]["extrinsic_R"] == [
        1.0,
        0.0,
        0.0,
        0.0,
        1.0,
        0.0,
        0.0,
        0.0,
        1.0,
    ]
    assert config["pcd_save"]["pcd_save_en"] is False


if __name__ == "__main__":
    main()
