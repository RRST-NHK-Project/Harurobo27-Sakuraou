import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import SetEnvironmentVariable
from launch_ros.actions import Node

def generate_launch_description():
    config = os.path.join(
        get_package_share_directory('slot_mux'),
        'config',
        'slot_mux.yaml'
    )
    return LaunchDescription([
        # 同じPCの中だけで通信する。既定(SUBNET)だと同じWi-Fiの別のPCの
        # /joy などが混ざる(RRSTで実際に起きた。robstride_ctrl の launch 参照)。
        # ros2can も同じPCで LOCALHOST を付けて起動すること。
        SetEnvironmentVariable('ROS_AUTOMATIC_DISCOVERY_RANGE','LOCALHOST'),
        Node(
            package = 'slot_mux',
            executable = 'slot_mux_node',
            name = 'slot_mux_node',
            output = 'screen',
            parameters = [config],
        ),

    ])