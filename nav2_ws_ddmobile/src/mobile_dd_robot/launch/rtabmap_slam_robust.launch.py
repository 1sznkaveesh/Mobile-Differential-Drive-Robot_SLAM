#!/usr/bin/env python3

import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, DeclareLaunchArgument, SetEnvironmentVariable
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
import xacro


def generate_launch_description():

    package_name = "mobile_dd_robot"
    robot_name = "diff_drive_robot"

    # ================= ROBOT DESCRIPTION =================
    xacro_file = os.path.join(
        get_package_share_directory(package_name),
        "model",
        "robot_with_camera.xacro"
    )

    robot_description_config = xacro.process_file(xacro_file)
    robot_description = robot_description_config.toxml()

    # ================= WORLD =================
    world_file = os.path.join(
        get_package_share_directory("turtlebot3_gazebo"),
        "worlds",
        "turtlebot3_dqn_stage4.world"
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                get_package_share_directory("gazebo_ros"),
                "launch",
                "gazebo.launch.py"
            )
        ),
        launch_arguments={"world": world_file}.items()
    )

    # ================= STATE PUBLISHER =================
    state_publisher = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{
            "robot_description": robot_description,
            "use_sim_time": True
        }]
    )

    # ================= SPAWN ROBOT =================
    spawn_robot = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=[
            "-topic", "robot_description",
            "-entity", robot_name
        ],
        output="screen"
    )

    # ================= RTABMAP PARAMETERS =================
    rtabmap_params = [{
        "frame_id": "body_link",      # must match the robot base frame
        "use_sim_time": True,
        "RGBD/OptimizeMaxError": "0.1", 
        "Rtabmap/DetectionRate": "2.0", # Increase this if your PC can handle it
    # This is the big one:
        "publish_tf": True,
        "tf_delay": 0.05, # Reduce delay from default
        "subscribe_rgb": True,
        "subscribe_depth": True,
        "subscribe_scan": False,

        "Odom/Strategy": "0",         # Use external odometry
        "Reg/Force3DoF": "true",      # Ground robot
        "Grid/3D": "false",
        "Grid/CellSize": "0.05",
        "Grid/RangeMax": "4.0",

        "RGBD/LinearUpdate": "0.1",
        "RGBD/AngularUpdate": "0.1",

        "RGBD/CreateOccupancyGrid": "true",

        "Vis/MaxFeatures": "800",
        "Vis/MinInliers": "15",

        "Optimizer/Strategy": "1",
        "Optimizer/Robust": "true"
    }]

    rtabmap_remaps = [
        ("rgb/image", "/camera/d455/image_raw"),
        ("rgb/camera_info", "/camera/d455/camera_info"),  
        ("depth/image", "/camera/d455/depth/image_raw"),
        ("odom", "/odom"),
    ]

    rtabmap = Node(
        package="rtabmap_slam",
        executable="rtabmap",
        output="screen",
        parameters=rtabmap_params,
        remappings=rtabmap_remaps
    )

    rtabmap_viz = Node(
        package="rtabmap_viz",
        executable="rtabmap_viz",
        output="screen",
        parameters=rtabmap_params,
        remappings=rtabmap_remaps
    )

    return LaunchDescription([
        SetEnvironmentVariable('RCUTILS_LOGGING_USE_STDOUT', '1'),
        gazebo,
        state_publisher,
        spawn_robot,
        rtabmap,
        rtabmap_viz
    ])