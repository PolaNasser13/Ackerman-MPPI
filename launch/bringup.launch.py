import os
import subprocess
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node

PKG = get_package_share_directory('MPPI_Ackerman')

def generate_launch_description():
    use_sim_time = LaunchConfiguration('use_sim_time', default='false')
    map_yaml = os.path.join(PKG, 'maps', 'empty_map.yaml')
    nav2_params = os.path.join(PKG, 'config', 'nav2_params.yaml')
    bt_xml = os.path.join(PKG, 'behavior_trees', 'navigate_to_pose.xml')
    goal_file = LaunchConfiguration('goal_file', default='')
    publish_map_odom = LaunchConfiguration('publish_map_odom', default='true')
    use_urdf = LaunchConfiguration('use_urdf', default='true')

    # ============================================================
    # OPTIONAL: Robot State Publisher + URDF
    # ============================================================
    # Most users with external sensor fusion (EKF + LiDAR + cameras)
    # already publish all TF frames (map->odom, odom->base_footprint, etc.).
    # 
    # Set use_urdf:=false to completely skip loading the URDF.
    # This is the recommended setting for real hardware.
    #
    # Only keep use_urdf:=true if you need the robot model for
    # visualization or if your fusion does not publish base_link transforms.
    # ============================================================

    # We only construct the node when we might use it (condition handles it)
    xacro_file = os.path.join(PKG, 'urdf', 'ugv_rover.xacro')
    try:
        robot_description = subprocess.check_output(['xacro', xacro_file], text=True)
    except Exception:
        robot_description = ""

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        name='robot_state_publisher',
        parameters=[{'use_sim_time': use_sim_time, 'robot_description': robot_description}],
        output='screen',
        condition=IfCondition(use_urdf)
    )

    # ============================================================
    # OPTIONAL: Static map -> odom transform
    # ============================================================
    # Only publish if your sensor fusion does NOT already publish map->odom.
    # Default = true (safe for most outdoor setups that use GPS+IMU fusion).
    static_map_odom = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        arguments=['0', '0', '0', '0', '0', '0', 'map', 'odom'],
        parameters=[{'use_sim_time': use_sim_time}],
        condition=IfCondition(publish_map_odom)
    )

    # ============================================================
    # 1. LiDAR rear filter (removes points behind the rover)
    # ============================================================
    rear_scan_filter = Node(
        package='MPPI_Ackerman',
        executable='rear_sector_scan_filter.py',
        name='rear_sector_scan_filter',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'rear_sector_deg': 60.0,
            'input_topic': 'scan',
            'output_topic': 'scan_filtered',
        }]
    )

    # ============================================================
    # 2. BEV image merger (front + left + right segmented cameras)
    # ============================================================
    bev_merger = Node(
        package='MPPI_Ackerman',
        executable='generate_bev_grid.py',
        name='bev_segmentation_merger',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'front_topic': '/front_segmented',
            'left_topic': '/left_segmented',
            'right_topic': '/right_segmented',
            'output_topic': '/merged_lane_mask',
            'lane_is_black': True,
        }]
    )

    # ============================================================
    # 3. Convert BEV mask → PointCloud2 for costmap
    #    Requires TF: odom → base_footprint (from sensor fusion)
    # ============================================================
    bev_costmap = Node(
        package='MPPI_Ackerman',
        executable='bev_costmap_node.py',
        name='bev_costmap_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'input_topic': '/merged_lane_mask',
            'output_topic': '/bev_points',
            'map_size': 100,
            'resolution': 0.05,
            'lane_is_black': True,
            'odom_frame': 'odom',
            'robot_frame': 'base_footprint',
        }]
    )

    # ============================================================
    # 4. Ackermann controller (receives /cmd_vel from Nav2)
    #    You will later replace the publishing part with real serial.
    # ============================================================
    ackermann_controller = Node(
        package='MPPI_Ackerman',
        executable='ackermann_controller_node.py',
        name='ackermann_controller_node',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'wheel_base': 0.6934,
            'track_width': 0.5898,
            'wheel_radius': 0.09,
            'vx_max': 2.72,
            'max_accel': 3.0,
        }]
    )

    # ============================================================
    # 5. Full Nav2 stack (MPPI + Smac planner + costmaps + BT)
    # ============================================================
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(PKG, 'launch', 'nav2.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'params_file': nav2_params,
            'map': map_yaml,
            'bt_xml': bt_xml,
        }.items()
    )

    # ============================================================
    # 6. Load goals from YAML and send NavigateThroughPoses
    # ============================================================
    goal_from_file = Node(
        package='MPPI_Ackerman',
        executable='goal_from_file.py',
        name='goal_from_file',
        output='screen',
        parameters=[{
            'use_sim_time': use_sim_time,
            'goal_file': goal_file,
        }],
        condition=IfCondition(PythonExpression(["'", goal_file, "' != ''"]))
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('goal_file', default_value=''),
        DeclareLaunchArgument('publish_map_odom', default_value='true'),
        DeclareLaunchArgument('use_urdf', default_value='false'),   # RECOMMENDED: false for real hardware
        robot_state_publisher,
        static_map_odom,
        rear_scan_filter,
        bev_merger,
        bev_costmap,
        ackermann_controller,
        nav2_launch,
        goal_from_file,
    ])