#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    
    pkg_mobile_dd_robot = get_package_share_directory('mobile_dd_robot')
    nav2_params_file = os.path.join(pkg_mobile_dd_robot, 'config', 'nav2_params.yaml')
    bt_xml_path = os.path.join(pkg_mobile_dd_robot, 'config', 'nav_to_pose_simple.xml')
    
    use_sim_time = LaunchConfiguration('use_sim_time', default='true')
    
    declare_use_sim_time_cmd = DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation time')
    
    # Override bt_navigator to only use navigate_to_pose
    bt_nav_params = {
        'use_sim_time': True,
        'global_frame': 'map',
        'robot_base_frame': 'body_link',
        'odom_topic': '/odom',
        'bt_loop_duration': 10,
        'default_server_timeout': 20,
        'transform_tolerance': 0.1,
        'navigators': ['navigate_to_pose'],
        'navigate_to_pose.plugin': 'nav2_bt_navigator::NavigateToPoseNavigator',
        'default_nav_to_pose_bt_xml': bt_xml_path
    }
    
    # Launch all Nav2 nodes manually with your params
    from launch_ros.descriptions import ParameterFile
    
    controller_server = Node(
        package='nav2_controller',
        executable='controller_server',
        output='screen',
        parameters=[nav2_params_file],
        remappings=[('cmd_vel', 'cmd_vel')]
    )
    
    planner_server = Node(
        package='nav2_planner',
        executable='planner_server',
        output='screen',
        parameters=[nav2_params_file]
    )
    
    behavior_server = Node(
        package='nav2_behaviors',
        executable='behavior_server',
        output='screen',
        parameters=[nav2_params_file]
    )
    
    bt_navigator = Node(
        package='nav2_bt_navigator',
        executable='bt_navigator',
        output='screen',
        parameters=[nav2_params_file, bt_nav_params]
    )
    
    smoother_server = Node(
        package='nav2_smoother',
        executable='smoother_server',
        output='screen',
        parameters=[nav2_params_file]
    )
    
    waypoint_follower = Node(
        package='nav2_waypoint_follower',
        executable='waypoint_follower',
        output='screen',
        parameters=[nav2_params_file]
    )
    
    velocity_smoother = Node(
        package='nav2_velocity_smoother',
        executable='velocity_smoother',
        output='screen',
        parameters=[nav2_params_file]
    )
    
    lifecycle_manager = Node(
        package='nav2_lifecycle_manager',
        executable='lifecycle_manager',
        name='lifecycle_manager_navigation',
        output='screen',
        parameters=[{'use_sim_time': True},
                    {'autostart': True},
                    {'node_names': ['controller_server',
                                    'smoother_server',
                                    'planner_server',
                                    'behavior_server',
                                    'bt_navigator',
                                    'waypoint_follower',
                                    'velocity_smoother']}]
    )
    
    ld = LaunchDescription()
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(controller_server)
    ld.add_action(smoother_server)
    ld.add_action(planner_server)
    ld.add_action(behavior_server)
    ld.add_action(bt_navigator)
    ld.add_action(waypoint_follower)
    ld.add_action(velocity_smoother)
    ld.add_action(lifecycle_manager)
    
    return ld