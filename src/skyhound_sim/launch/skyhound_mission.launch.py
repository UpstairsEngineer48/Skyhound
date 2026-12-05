"""Skyhound mission: ONE Gazebo world, drone + hexapod.

    ros2 launch skyhound_sim skyhound_mission.launch.py
    ros2 launch skyhound_sim skyhound_mission.launch.py wp_delay:=20.0 max_victims:=3 rviz:=false
    ros2 launch skyhound_sim skyhound_mission.launch.py drone_follows:=true       # drone also flies its own A* tour
    ros2 launch skyhound_sim skyhound_mission.launch.py gait:=ripple               # 1 = tripod, 2 = ripple, 3 = rl (default)
    ros2 launch skyhound_sim skyhound_mission.launch.py rl_speed:=0.5 rl_debug:=true   # RL options (see the args below)
    ros2 launch skyhound_sim skyhound_mission.launch.py v_max:=0.25 despawn_drone:=true   # walking speed / free the sim of the drone

What happens
  1. Gazebo starts the world (skyhound_world.sdf = your drone arena, 1 ms physics for the hexapod) with the drone.
  2. After `wp_delay` s the drone flies the lawnmower sweep; mapper builds the map, victim_detector finds the markers.
  3. When /sweep/done + /mapping/final + /victims/final have all arrived the drone HOLDS its position (hold node)
     - or, with drone_follows:=true, planner + follower fly the drone's own A* tour instead -
     and the hexapod is spawned at (spawn_x, spawn_y) INSIDE the mapped area (so it never appears in the sweep images).
  4. hexapod bridges (/odom, /imu), joint controllers and the gait node start; hexa_planner builds the shortest-path
     visibility graph on the drone's map; hexa_autostart asks it for a tour through the victims (nearest first, then home)
     and hexa_controller walks it, publishing /cmd_vel to the gait node.

The gait is chosen with gait:= 1|tripod, 2|ripple, 3|rl (DEFAULT = rl, the RL policy node `rl_gait`).
  tripod / ripple: the old gait node is started WITHOUT a terminal, its gait and 'world' frame come from parameters, and the
                   controller gets cmd_frame=gait_world, gait_ref_yaw=spawn_yaw.
  rl:              `rl_gait` runs on simulation time (a /clock bridge is started for it), the controller gets cmd_frame=body.
                   The controller closes the loop on /odom, so rl_gait's own heading / straight-line holds are OFF here
                   (rl_yaw_hold / rl_track_hold) and only its stand-still hold stays on.
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, IncludeLaunchDescription, LogInfo, RegisterEventHandler, TimerAction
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
        DeclareLaunchArgument('gait', default_value='rl', description='hexapod gait: 1 = tripod | 2 = ripple | 3 = rl (RL policy, default)'),
        DeclareLaunchArgument('rl_speed', default_value='1.0', description='rl only: speed limiter, multiplies every command (1.0 = off, 0.5 = half speed)'),
        DeclareLaunchArgument('rl_debug', default_value='false', description='rl only: print the straight-line debug line once per second'),
        DeclareLaunchArgument('rl_yaw_hold', default_value='false', description='rl only: heading hold inside rl_gait (the mission controller already steers)'),
        DeclareLaunchArgument('rl_track_hold', default_value='false', description='rl only: straight-line hold inside rl_gait (the mission controller already steers)'),
        DeclareLaunchArgument('rl_clock_bridge', default_value='true', description='rl only: start a /clock bridge (rl_gait runs on sim time); false if you bridge /clock yourself'),
        DeclareLaunchArgument('v_max', default_value='0.30', description='rl only: cruise speed the controller commands [m/s]. Policy is trained to 0.4; Gazebo walks ~20 % faster than commanded (0.3 -> ~0.37). Old default was 0.12'),
        DeclareLaunchArgument('despawn_drone', default_value='false', description='true: remove the drone from Gazebo once the hexapod is released (less to simulate/render -> higher real-time factor). Ignored with drone_follows:=true. UNTESTED in Gazebo'),
        DeclareLaunchArgument('fast_collision', default_value='true', description='true: spawn hexapod_rl.urdf.xacro (box collisions instead of ~340k-triangle STL collision meshes) -> much higher Gazebo real-time factor. false: the original mesh-collision hexapod.urdf.xacro'),
        DeclareLaunchArgument('gui', default_value='true', description='false: Gazebo server only, no Gazebo window (higher real-time factor; watch in RViz)'),
        DeclareLaunchArgument('markers', default_value='true', description='RViz position markers + velocity arrows for the drone and the hexapod'),
        DeclareLaunchArgument('max_victims', default_value='0', description='0 = all victims, N = the N nearest'),
        DeclareLaunchArgument('hexa_start_delay', default_value='10.0', description='s between hexapod odometry and the first plan request'),
    ]

    # ---------------------------------------------------------------- world + drone
    sim = IncludeLaunchDescription(PythonLaunchDescriptionSource(sim_file),
                                   launch_arguments={'world': 'skyhound_world.sdf', 'gui': LC('gui')}.items())
    tf = Node(package='tf2_ros', executable='static_transform_publisher', name='map_to_world',
              arguments=['--x', '0', '--y', '0', '--z', '0', '--yaw', '0', '--pitch', '0', '--roll', '0',
                         '--frame-id', 'map', '--child-frame-id', 'world'])
    rviz = Node(package='rviz2', executable='rviz2', name='rviz2', output='log', arguments=['-d', rviz_cfg],
                condition=IfCondition(LC('rviz')))
    ox=ParameterValue(PythonExpression(["float('",LC('spawn_x'),"') if '",LC('odom_relative'),"' == 'true' else 0.0"]),value_type=float)
    oy=ParameterValue(PythonExpression(["float('",LC('spawn_y'),"') if '",LC('odom_relative'),"' == 'true' else 0.0"]),value_type=float)
    oyaw=ParameterValue(PythonExpression(["float('",LC('spawn_yaw'),"') if '",LC('odom_relative'),"' == 'true' else 0.0"]),value_type=float)
    frame={'odom_x':ox,'odom_y':oy,'odom_yaw':oyaw}
    markers=Node(package='hexacopter_control',executable='robot_markers',name='robot_markers',output='screen',
                   parameters=[frame],condition=IfCondition(LC('markers')))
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
        g = context.perform_substitution(LC('gait')).strip().lower()
        g = {'1': 'tripod', '2': 'ripple', '3': 'rl'}.get(g, g)
        note = []
        if g not in ('tripod', 'ripple', 'rl'):
            note = [LogInfo(msg=f"[skyhound] unknown gait '{g}' (options: 1 tripod, 2 ripple, 3 rl), using rl")]
            g = 'rl'
        rl = g == 'rl'
        fast = context.perform_substitution(LC('fast_collision')).strip().lower() == 'true'
        spawn = IncludeLaunchDescription(
            PythonLaunchDescriptionSource(spawn_file),
            launch_arguments={'spawn_x': LC('spawn_x'), 'spawn_y': LC('spawn_y'), 'spawn_z': '0.455',
                              'spawn_yaw': LC('spawn_yaw'), 'world_name': 'multicopter',
                              'camera_prefix': '/hexa',
                              'urdf': 'hexapod_rl.urdf.xacro' if fast else 'hexapod.urdf.xacro'}.items())
        odom_bridge = Node(package='ros_gz_bridge', executable='parameter_bridge', name='hexa_odom_bridge',
                           arguments=['/odom@nav_msgs/msg/Odometry[ignition.msgs.Odometry'], output='screen')
        if rl:
            bridge_on = context.perform_substitution(LC('rl_clock_bridge')).strip().lower() == 'true'
            clock = [Node(package='ros_gz_bridge', executable='parameter_bridge', name='hexa_clock_bridge',
                          arguments=['/clock@rosgraph_msgs/msg/Clock[ignition.msgs.Clock'], output='screen')] if bridge_on else []
            gait = clock + [TimerAction(period=10.0, actions=[
                Node(package='hexapod_control', executable='rl_gait', name='rl_gait', output='screen',
                     parameters=[{'use_sim_time': True, 'speed_scale': fl('rl_speed'), 'hold_idle': True,
                                  'yaw_hold': ParameterValue(LC('rl_yaw_hold'), value_type=bool),
                                  'track_hold': ParameterValue(LC('rl_track_hold'), value_type=bool),
                                  'debug': ParameterValue(LC('rl_debug'), value_type=bool)}])])]
        else:
            gait = [TimerAction(period=10.0, actions=[
                Node(package='hexapod_control', executable='cmd_vel_gait', name='cmd_vel_gait', output='screen',
                     parameters=[{'gait': g, 'frame': 'world'}])])]
        speed={'v_max':fl('v_max'),'gait_max_vx':0.4,'gait_max_vy':0.4} if rl else {'v_max':0.12,'gait_max_vx':0.15,'gait_max_vy':0.10}   # rl: policy limits; tripod/ripple: exactly as before
        planner = Node(package='hexapod_control', executable='planner_node', name='hexa_planner', output='screen',
                       parameters=[nav_cfg, frame, {'start_x': fl('spawn_x'), 'start_y': fl('spawn_y'),
                                                    'max_victims': ParameterValue(LC('max_victims'), value_type=int),
                                                    'use_sim_time': False}])
        controller = Node(package='hexapod_control', executable='controller_node', name='hexa_controller', output='screen',
                          parameters=[nav_cfg, frame, speed, {'cmd_frame': 'body' if rl else 'gait_world', 'gait_ref_yaw': fl('spawn_yaw'),
                                                       'use_sim_time': False}])
        autostart = Node(package='hexapod_control', executable='hexa_autostart', name='hexa_autostart', output='screen',
                         parameters=[{'delay': fl('hexa_start_delay'), 'mode': 'victims', 'use_sim_time': False}])
        despawn=[]
        if context.perform_substitution(LC('despawn_drone')).strip().lower() == 'true' and context.perform_substitution(LC('drone_follows')).strip().lower() != 'true':
            despawn=[TimerAction(period=5.0,actions=[ExecuteProcess(
                cmd=['ign','service','-s','/world/multicopter/remove','--reqtype','ignition.msgs.Entity','--reptype','ignition.msgs.Boolean',
                     '--timeout','5000','--req','name: \"X4\" type: MODEL'],output='screen')])]
        return [LogInfo(msg=f'[skyhound] map final, drone holds -> spawning the hexapod (gait: {g})'), *note,
                spawn, odom_bridge, *gait, planner, controller, autostart, *despawn]

    return LaunchDescription([*args, sim, tf, rviz, markers, *mapping, *drone_tour, hold, wait,
                              RegisterEventHandler(OnProcessExit(target_action=wait, on_exit=release_hexapod)),
                              wp])
