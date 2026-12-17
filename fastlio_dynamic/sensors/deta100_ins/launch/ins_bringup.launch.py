# -*- coding: utf-8 -*-
"""launch: 拉起 DETA100 惯导节点(可同时录包)。

    ros2 launch deta100_ins ins_bringup.launch.py
    ros2 launch deta100_ins ins_bringup.launch.py host:=192.168.1.10 port:=4001
    ros2 launch deta100_ins ins_bringup.launch.py record:=true seconds:=30
"""
import os
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    pkg = get_package_share_directory("deta100_ins")
    default_params = os.path.join(pkg, "config", "params.yaml")

    args = [
        DeclareLaunchArgument("params_file", default_value=default_params,
                              description="参数 yaml"),
        DeclareLaunchArgument("host", default_value="192.168.1.10"),
        DeclareLaunchArgument("transport", default_value="tcp", choices=["tcp", "udp"]),
        DeclareLaunchArgument("port", default_value="4001",
                              description="TCP remote port or UDP local receive port"),
        DeclareLaunchArgument("mode", default_value="fdilink"),
        DeclareLaunchArgument("topic_prefix", default_value="/ins"),
        DeclareLaunchArgument("log_gps_heading", default_value="false",
                              description="在终端显示惯导经纬度、高度和 heading"),
        DeclareLaunchArgument("log_imu", default_value="false",
                              description="在终端周期显示 IMU 姿态、角速度和线加速度"),
        DeclareLaunchArgument("log_imu_interval_sec", default_value="1.0",
                              description="IMU 终端输出间隔(秒)"),
        DeclareLaunchArgument("node_name", default_value="deta100_ins"),
        DeclareLaunchArgument("record", default_value="false",
                              description="true=同时录包"),
        DeclareLaunchArgument("seconds", default_value="10"),
        DeclareLaunchArgument("out", default_value=""),
    ]

    node = Node(
        package="deta100_ins",
        executable="deta100_ins_node",
        name=LaunchConfiguration("node_name"),
        output="screen",
        parameters=[
            LaunchConfiguration("params_file"),
            {
                "host": LaunchConfiguration("host"),
                "transport": LaunchConfiguration("transport"),
                "port": LaunchConfiguration("port"),
                "mode": LaunchConfiguration("mode"),
                "topic_prefix": LaunchConfiguration("topic_prefix"),
                "log_gps_heading": ParameterValue(
                    LaunchConfiguration("log_gps_heading"), value_type=bool),
                "log_imu": ParameterValue(
                    LaunchConfiguration("log_imu"), value_type=bool),
                "log_imu_interval_sec": ParameterValue(
                    LaunchConfiguration("log_imu_interval_sec"), value_type=float),
            },
        ],
    )

    acts = args + [node]

    if LaunchConfiguration("record") == "true":
        rec = ExecuteProcess(
            cmd=["ros2", "bag", "record", "-s", "sqlite3",
                 "-o", LaunchConfiguration("out"),
                 LaunchConfiguration("topic_prefix") + "/imu",
                 LaunchConfiguration("topic_prefix") + "/odometry",
                 LaunchConfiguration("topic_prefix") + "/pose",
                 LaunchConfiguration("topic_prefix") + "/raw",
                 LaunchConfiguration("topic_prefix") + "/bytes"],
            output="screen",
        )
        acts.append(rec)

    return LaunchDescription(acts)
