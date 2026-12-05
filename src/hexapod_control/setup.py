import os
from glob import glob
from setuptools import find_packages, setup

package_name = 'hexapod_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml')),
        (os.path.join('share', package_name, 'policies'), glob('policies/*')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='pranjal',
    maintainer_email='workpran48@gmail.com',
    description='Shortest-path planning on the hexacopter map and a waypoint controller for the hexapod gait node',
    license='Apache-2.0',
    extras_require={'test': ['pytest']},
    entry_points={
        'console_scripts': [
            'planner_node=hexapod_control.planner_node:main',
            'controller_node=hexapod_control.controller_node:main',
            'sdf_to_map=hexapod_control.sdf_to_map:main',
            'offline_demo=hexapod_control.offline_demo:main',
            'wait_sweep_done=hexapod_control.mission_nodes:wait_main',
            'hexa_autostart=hexapod_control.mission_nodes:autostart_main',
            'cmd_vel_gait=hexapod_control.cmd_vel_fixed_heading:main',
            'rl_gait=hexapod_control.rl_gait:main',
            'cmd_vel_gait_debug=hexapod_control.cmd_vel_fixed_heading_debug:main',
            'pretty_teleop=hexapod_control.pretty_teleop:main',
            'gait_forward=hexapod_control.forward:main',
            'gait_forward_closed=hexapod_control.forward_closed:main',
            'gait_ripple=hexapod_control.ripple:main',
            'gait_ripple_closed=hexapod_control.ripple_closed:main',
            'gait_sideways=hexapod_control.sideways:main',
            'gait_sideways_closed=hexapod_control.sideways_closed:main',
        ],
    },
)
