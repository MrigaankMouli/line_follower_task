import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():
    pkg_share = get_package_share_directory('line_follower_robot')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')

    xacro_file = os.path.join(pkg_share, 'urdf', 'robot.urdf.xacro')
    world_file = os.path.join(pkg_share, 'worlds', 'line_world.sdf')
    bridge_config = os.path.join(pkg_share, 'config', 'bridge_config.yaml')

    robot_description_config = xacro.process_file(xacro_file)
    robot_description = {'robot_description': robot_description_config.toxml()}

    world_arg = DeclareLaunchArgument(
        'world', default_value=world_file,
        description='Full path to the world sdf file to load'
    )

    # Start Gazebo (gz sim) with the line-follower world
    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ros_gz_sim_share, 'launch', 'gz_sim.launch.py')
        ),
        launch_arguments={'gz_args': ['-r ', LaunchConfiguration('world')]}.items()
    )

    # Publish robot_description + tf from URDF
    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        output='screen',
        parameters=[robot_description, {'use_sim_time': True}]
    )

    # Spawn the robot into the running world from /robot_description
    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        name='spawn_line_follower',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'line_follower_robot',
            '-x', '-1.4', '-y', '1.0', '-z', '0.05',
            '-Y', '0.0'
        ],
        output='screen'
    )

    # ROS <-> Gazebo topic bridge (cmd_vel, odom, tf, camera, clock, joint_states)
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='ros_gz_bridge',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True
        }],
        output='screen'
    )

    # The line-follower control node (reads camera image, publishes cmd_vel)
    line_follower_node = Node(
        package='line_follower_robot',
        executable='line_follower_node',
        name='line_follower_node',
        output='screen',
        parameters=[{'use_sim_time': True}]
    )

    return LaunchDescription([
        world_arg,
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        bridge,
        line_follower_node,
    ])
