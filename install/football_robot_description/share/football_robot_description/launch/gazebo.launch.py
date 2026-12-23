import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import AppendEnvironmentVariable, IncludeLaunchDescription, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

def generate_launch_description():
    share = get_package_share_directory('football_robot_description')
    with open(os.path.join(share, 'urdf', 'amr_gazebo.urdf')) as f:
        urdf = f.read().replace(
    'CONTROLLERS_YAML',
    os.path.expanduser('~/football_robot_ws/controllers.yaml')
)
    gz = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('ros_gz_sim'), 'launch', 'gz_sim.launch.py')),
        launch_arguments={'gz_args': '-r empty.sdf'}.items())
    state_pub = Node(package='robot_state_publisher', executable='robot_state_publisher',
                     parameters=[{'robot_description': urdf, 'use_sim_time': True}])
    clock = Node(package='ros_gz_bridge', executable='parameter_bridge',
                 arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock'])
    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-topic', 'robot_description', '-name', 'amr', '-z', '0.222'])
    controllers = Node(package='controller_manager', executable='spawner',
                       arguments=[
    'joint_state_broadcaster',
    'left_leg_controller',
    'right_leg_controller'
   ]
)
    return LaunchDescription([
        AppendEnvironmentVariable('GZ_SIM_RESOURCE_PATH', os.path.dirname(share)),
        gz, state_pub, clock, spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[controllers])),
    ])
