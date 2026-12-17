from pathlib import Path
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, Shutdown
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def include(package, launch, **kwargs):
    path=Path(get_package_share_directory(package))/"launch"/launch
    return IncludeLaunchDescription(PythonLaunchDescriptionSource(str(path)),
                                    launch_arguments=kwargs.items())

def generate_launch_description():
    cfg=Path(__file__).resolve().parents[1]/"config/fairy.yaml"
    return LaunchDescription([
        Node(package="rslidar_sdk", executable="rslidar_sdk_node", output="screen",
             parameters=[{"config_path":str(cfg)}], on_exit=Shutdown(reason="雷达驱动退出")),
        include("deta100_ins","ins_bringup.launch.py",transport="udp",port="8001"),
        include("deta100_process","deta100_process.launch.py"),
    ])
