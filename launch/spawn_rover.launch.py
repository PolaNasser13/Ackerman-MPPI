from launch import LaunchDescription
from launch_ros.actions import Node
from launch.actions import ExecuteProcess

def generate_launch_description():
    return LaunchDescription([
        ExecuteProcess(
            cmd=['gz', 'sim', '-v', '4', '-r', 'empty.sdf'],
            output='screen'
        ),
        Node(
            package='ros_gz_sim',
            executable='spawn_entity.py',
            arguments=['-entity', 'ugv_rover', '-file', 'ugv_rover.xacro'],
            output='screen'
        )
    ])