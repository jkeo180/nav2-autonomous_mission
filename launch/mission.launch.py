import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    # 1. Build the path to 'config/mission_params.yaml'
    config_path = os.path.join(
        get_package_share_directory('autonomous_mission'),
        'config',
        'mission_params.yaml'
    )

    # 2. Define the Node() action
    mission_node = Node(
        package='autonomous_mission',
        executable='reactive_patrol',
        output='screen',
        parameters=[config_path]
    )
     # 3. Return LaunchDescription([...])
    return LaunchDescription([
        mission_node
    ])