import os
import subprocess

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG    = get_package_share_directory('MPPI_Ackerman')
GZ_PKG = get_package_share_directory('ros_gz_sim')


def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')

    xacro_file        = os.path.join(PKG, 'urdf', 'ugv_rover.xacro')
    robot_description = subprocess.check_output(['xacro', xacro_file], text=True)
    controllers_yaml  = os.path.join(PKG, 'config', 'ros2_controllers.yaml')

    gz_sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(GZ_PKG, 'launch', 'gz_sim.launch.py')),
        launch_arguments={
            'gz_args': '-r ' + os.path.join(PKG, 'worlds', 'simple_world.sdf'),
            'on_exit_shutdown': 'true',
        }.items(),
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'use_sim_time': use_sim_time, 'robot_description': robot_description}],
    )

    spawn_robot = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=['-name', 'MPPI_Ackerman', '-topic', 'robot_description',
                   '-x', '0.0', '-y', '0.0', '-z', '0.21'],
        output='screen',
    )

    gz_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='gz_bridge',
        arguments=[
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/imu@sensor_msgs/msg/Imu[gz.msgs.IMU',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
        ],
        parameters=[{'use_sim_time': False}],
        output='screen',
    )

    odom_to_tf = Node(
        package='MPPI_Ackerman',
        executable='odom_to_tf.py',
        name='odom_to_tf',
        parameters=[{'use_sim_time': True}],
        output='screen',
    )

    ackermann_node = Node(
        package='MPPI_Ackerman',
        executable='ackermann_controller_node.py',
        name='ackermann_controller_node',
        parameters=[{
            'use_sim_time': use_sim_time,
            'wheel_base':   0.6934,
            'track_width':  0.5898,
            'wheel_radius': 0.09,
            'vx_max':       2.72,
            'max_accel':    3.0,
        }],
        output='screen',
    )

    jsb_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['joint_state_broadcaster', '--param-file', controllers_yaml,
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )

    steering_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['steeringController', '--param-file', controllers_yaml,
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )

    wheel_spawner = Node(
        package='controller_manager', executable='spawner',
        arguments=['wheelVelocityController', '--param-file', controllers_yaml,
                   '--controller-manager', '/controller_manager'],
        output='screen',
    )

    delayed_spawners = TimerAction(period=5.0, actions=[jsb_spawner, steering_spawner, wheel_spawner])

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        gz_sim,
        robot_state_publisher,
        spawn_robot,
        gz_bridge,
        odom_to_tf,
        ackermann_node,
        delayed_spawners,
    ])