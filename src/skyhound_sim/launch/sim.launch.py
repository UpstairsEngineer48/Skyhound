import os
from ament_index_python.packages import get_package_share_directory, get_package_prefix, PackageNotFoundError
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node

def generate_launch_description():
    worlds=os.path.join(get_package_share_directory('skyhound_sim'),'worlds')
    m=os.path.join(get_package_share_directory('hexacopter_description'),'models')
    res=m+':'+os.environ.get('IGN_GAZEBO_RESOURCE_PATH','')
    plg=os.environ.get('IGN_GAZEBO_PLUGIN_PATH','')
    try:   # same paths hexa_description/spawn_hexa.launch.py sets, but the Gazebo SERVER has to see them
        hd=get_package_share_directory('hexa_description')
        res+=':'+hd+'/models:'+os.path.dirname(hd)
        plg+=':'+get_package_prefix('hexa_description')+'/lib:/usr/lib/x86_64-linux-gnu/ign-gazebo-6/plugins'
    except PackageNotFoundError:
        pass
    sp=os.environ.get('IGN_GAZEBO_SYSTEM_PLUGIN_PATH','')
    try:   # patched gz_ros2_control (gain 0.5, tools/setup_patched_plugin.sh): its lib dir goes FIRST so it beats the apt plugin
        sp=get_package_prefix('gz_ros2_control')+'/lib'+(':'+sp if sp else '')
    except PackageNotFoundError:
        pass
    env={'IGN_GAZEBO_RESOURCE_PATH':res,'IGN_GAZEBO_PLUGIN_PATH':plg,'IGN_GAZEBO_SYSTEM_PLUGIN_PATH':sp}
    world=DeclareLaunchArgument('world',default_value='hexacopter.sdf',
                                description='file in skyhound_sim/worlds (skyhound_world.sdf = drone + hexapod physics)')
    gui=DeclareLaunchArgument('gui',default_value='true',
                              description='false: run the Gazebo SERVER only (no Gazebo window) - noticeably higher real-time factor; use RViz to watch')
    wpath=PathJoinSubstitution([worlds,LaunchConfiguration('world')])
    sim=ExecuteProcess(cmd=['ign','gazebo','-r',wpath],additional_env=env,output='screen',
                       condition=IfCondition(LaunchConfiguration('gui')))
    sim_server=ExecuteProcess(cmd=['ign','gazebo','-r','-s',wpath],additional_env=env,output='screen',
                              condition=UnlessCondition(LaunchConfiguration('gui')))
    cam='/world/multicopter/model/X4/link/base_link/sensor/camera_down'
    args=['/X4/gazebo/command/twist@geometry_msgs/msg/Twist]ignition.msgs.Twist',
        '/X4/enable@std_msgs/msg/Bool]ignition.msgs.Boolean',
        '/model/X4/odometry@nav_msgs/msg/Odometry[ignition.msgs.Odometry',
        cam+'/image@sensor_msgs/msg/Image[ignition.msgs.Image',
        cam+'/camera_info@sensor_msgs/msg/CameraInfo[ignition.msgs.CameraInfo']
    remaps=[(cam+'/image','/camera/image_raw'),(cam+'/camera_info','/camera/camera_info')]
    br=Node(package='ros_ign_bridge',executable='parameter_bridge',arguments=args,remappings=remaps,output='screen')
    return LaunchDescription([world,gui,sim,sim_server,br])
