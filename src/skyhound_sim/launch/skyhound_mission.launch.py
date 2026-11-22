"""Skyhound mission: ONE Gazebo world, drone + hexapod.

    ros2 launch skyhound_sim skyhound_mission.launch.py
    ros2 launch skyhound_sim skyhound_mission.launch.py wp_delay:=20.0 max_victims:=3 rviz:=false
    ros2 launch skyhound_sim skyhound_mission.launch.py drone_follows:=true       # drone also flies its own A* tour

What happens
  1. Gazebo starts the world (skyhound_world.sdf = your drone arena, 1 ms physics for the hexapod) with the drone.
  2. After `wp_delay` s the drone flies the lawnmower sweep; mapper builds the map, victim_detector finds the markers.
  3. When /sweep/done + /mapping/final + /victims/final have all arrived the drone HOLDS its position (hold node)
     - or, with drone_follows:=true, planner + follower fly the drone's own A* tour instead -
     and the hexapod is spawned at (spawn_x, spawn_y) INSIDE the mapped area (so it never appears in the sweep images).
  4. hexapod bridges (/odom, /imu), joint controllers and the gait node start; hexa_planner builds the shortest-path
     visibility graph on the drone's map; hexa_autostart asks it for a tour through the victims (nearest first, then home)
     and hexa_controller walks it, publishing /cmd_vel to the gait node.

The gait node is started WITHOUT a terminal, so its gait and frame come from parameters (gait:=ripple by default,
'world' command frame); the controller is told the matching frame (cmd_frame=gait_world, gait_ref_yaw=spawn_yaw).
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, RegisterEventHandler, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def fl(name):
    return ParameterValue(LC(name), value_type=float)


def generate_launch_description():
    share = get_package_share_directory
    sim_file = os.path.join(share('skyhound_sim'), 'launch', 'sim.launch.py')
    spawn_file = os.path.join(share('hexa_description'), 'launch', 'spawn_hexa.launch.py')
    rviz_cfg = os.path.join(share('skyhound_sim'), 'rviz', 'skyhound.rviz')
    nav_cfg = os.path.join(share('hexapod_control'), 'config', 'hexapod_control.yaml')

    args = [
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('wp_delay', default_value='15.0', description='s before the drone starts sweeping (Gazebo load time)'),
        DeclareLaunchArgument('drone_follows', default_value='false', description='true: the drone also flies its own A* tour'),
        DeclareLaunchArgument('spawn_x', default_value='4.1', description='hexapod spawn; must lie inside the mapped area (x >= 2.7)'),
        DeclareLaunchArgument('spawn_y', default_value='0.0'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('odom_relative', default_value='false',
                              description='true if /odom of the hexapod starts at 0,0 at its spawn pose instead of world coordinates'),
        DeclareLaunchArgument('gait', default_value='ripple', description='hexapod gait: ripple | tripod'),
        DeclareLaunchArgument('max_victims', default_value='0', description='0 = all victims, N = the N nearest'),
        DeclareLaunchArgument('hexa_start_delay', default_value='10.0', description='s between hexapod odometry and the first plan request'),
    ]

    # ---------------------------------------------------------------- world + drone
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_file),
                                   launch_arguments={'world': 'skyhound_world.sdf'}.items())
    tf = Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_world',
              arguments=['--x', '0', '--y', '0', '--z', '0', '--yaw', '0', '--pitch', '0', '--roll', '0',
                         '--frame-id', 'map', '--child-frame-id', 'world'])
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='log', arguments=['-d', rviz_cfg],
                condition=IfCondition(LC('rviz')))
    mapping = [Node(package='hexacopter_control', executable=e, name=e, output='screen')
               for e in ('mapper', 'victim_detector')]
    drone_tour = [Node(package='hexacopter_control', executable=e, name=e, output='screen',
                       condition=IfCondition(LC('drone_follows'))) for e in ('planner', 'follower')]
    hold = Node(package='hexacopter_control', executable='hold', name='hold', output='screen',
                condition=UnlessCondition(LC('drone_follows')))
    wp = TimerAction(period=LC('wp_delay'),
                     actions=[Node(package='hexacopter_control', executable='wp', name='wp', output='screen')])

    # ---------------------------------------------------------------- hexapod (released when the map is final)
    wait = Node(package='hexapod_control', executable='wait_sweep_done', name='wait_sweep_done', output='screen')

    def release_hexapod(event, context):
        if event.returncode != 0:                       # killed (Ctrl-C) instead of finished
            return []
        spawn = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(spawn_file),
            launch_arguments={'spawn_x': LC('spawn_x'), 'spawn_y': LC('spawn_y'), 'spawn_z': '0.455',
                              'spawn_yaw': LC('spawn_yaw'), 'world_name': 'multicopter',
                              'camera_prefix': '/hexa'}.items())
        odom_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='hexa_odom_bridge',
                           arguments=['/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry'], output='screen')
        gait = TimerAction(period=10.0, actions=[
            Node(package='hexapod_control', executable='cmd_vel_gait', name='cmd_vel_gait', output='screen',
                 parameters=[{'gait': LC('gait'), 'frame': 'world'}])])
        ox = ParameterValue(PythonExpression(["float('", LC('spawn_x'), "') if '", LC('odom_relative'), "' == 'true' else 0.0"]), value_type=float)
        oy = ParameterValue(PythonExpression(["float('", LC('spawn_y'), "') if '", LC('odom_relative'), "' == 'true' else 0.0"]), value_type=float)
        oyaw = ParameterValue(PythonExpression(["float('", LC('spawn_yaw'), "') if '", LC('odom_relative'), "' == 'true' else 0.0"]), value_type=float)
        frame = {'odom_x': ox, 'odom_y': oy, 'odom_yaw': oyaw}
        planner = Node(package='hexapod_control', executable='planner_node', name='hexa_planner', output='screen',
                       parameters=[nav_cfg, frame, {'start_x': fl('spawn_x'), 'start_y': fl('spawn_y'),
                                                    'max_victims': ParameterValue(LC('max_victims'), value_type=int),
                                                    'use_sim_time': False}])
        controller = Node(package='hexapod_control', executable='controller_node', name='hexa_controller', output='screen',
                          parameters=[nav_cfg, frame, {'cmd_frame': 'gait_world', 'gait_ref_yaw': fl('spawn_yaw'),
                                                       'use_sim_time': False}])
        autostart = Node(package='hexapod_control', executable='hexa_autostart', name='hexa_autostart', output='screen',
                         parameters=[{'delay': fl('hexa_start_delay'), 'mode': 'victims', 'use_sim_time': False}])
        return [LogInfo(msg='[skyhound] map final, drone holds -> spawning the hexapod'),
                spawn, odom_bridge, gait, planner, controller, autostart]

    return LaunchDescription([*args, sim, tf, rviz, *mapping, *drone_tour, hold, wait,
                              RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=release_hexapod)),
                              wp])
