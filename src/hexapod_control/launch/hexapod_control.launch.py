import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory('hexapod_control'), 'config', 'hexapod_control.yaml')
    sim_time = {'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)}
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false', description='only if /clock is bridged'),
        DeclareLaunchArgument('cmd_frame', default_value='body', description="body | gait_world (must match the gait node)"),
        DeclareLaunchArgument('map_file', default_value='', description='optional ~/hexacopter_map.yaml instead of the /map topic'),
        Node(package='hexapod_control', executable='planner_node', name='hexa_planner', output='screen',
             parameters=[cfg, sim_time, {'map_file': LaunchConfiguration('map_file')}]),
        Node(package='hexapod_control', executable='controller_node', name='hexa_controller', output='screen',
             parameters=[cfg, sim_time, {'cmd_frame': LaunchConfiguration('cmd_frame')}]),
    ])
