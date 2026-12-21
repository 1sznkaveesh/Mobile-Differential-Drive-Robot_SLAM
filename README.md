# Visual SLAM and Autonomous Navigation for a Six-Wheeled Differential-Drive Robot

A ROS 2 Humble project, built and tested in Gazebo. A custom six-wheeled differential-drive
robot builds a map of a maze using **RTAB-Map RGB-D SLAM**, with no LiDAR: an RGB-D camera
(a simulated Intel RealSense D455) plus wheel odometry. It then navigates to goals in that
map with **Nav2**.

Write-up: <https://1sznkaveesh.github.io/projects/slam.html>

<p align="center">
  <img src="docs/rtabmap-map.png" alt="RTAB-Map view: camera image with tracked features, 3D point-cloud map and occupancy grid" width="780">
  <br><em>RTAB-Map while mapping: tracked image features (left) and the reconstructed map (right).</em>
</p>

<p align="center">
  <img src="docs/nav2-costmap.jpg" alt="RViz: inflated costmap built from the camera, with the robot following a planned path" width="780">
  <br><em>Nav2: the inflated costmap built from depth data, and the planned path to a goal.</em>
</p>

## Pipeline

```
 Gazebo (TurtleBot3 DQN stage-4 maze)
   ├─ diff-drive plugin ─────────▶ /odom  (wheel odometry, odom → body_link)
   └─ RGB-D camera (1280×720, 30 Hz) ─▶ colour image, depth image, point cloud
                     │
                     ▼
       RTAB-Map  (visual features + wheel odometry, 3-DoF graph SLAM)
         ├─ loop closure and graph optimization  ─▶ map → odom TF
         └─ occupancy grid from depth             ─▶ /map
                     │
                     ▼
       Nav2  (global costmap from /map, local voxel costmap from the depth point cloud)
         NavFn planner → Regulated Pure Pursuit controller → /cmd_vel
```

## Repository layout

The repository holds **two ROS 2 workspaces** that contain the same package,
`mobile_dd_robot`, at two stages of the project. Build one or the other, not both in the
same shell.

| Workspace | What it contains | Use it for |
|---|---|---|
| repository root (`src/`) | Robot model, Gazebo world, RTAB-Map **SLAM** and **localization** launch files with a detailed RTAB-Map configuration | Mapping and localization only |
| `nav2_ws_ddmobile/` | The same robot plus a **Nav2** configuration, a custom behaviour tree, a Nav2 launch file and RViz view | Mapping and autonomous navigation |

```
src/mobile_dd_robot/                     (nav2_ws_ddmobile/src/mobile_dd_robot/ has the same layout, plus Nav2 files)
├── launch/
│   ├── rtabmap_slam_robust.launch.py    Gazebo + robot + RTAB-Map in mapping mode
│   ├── rtabmap_localization.launch.py   Gazebo + robot + RTAB-Map localizing in a saved map
│   └── navigation.launch.py             (Nav2 workspace) Nav2 servers and lifecycle manager
├── config/
│   ├── rtabmap.rviz
│   ├── nav2_params.yaml                 (Nav2 workspace) planner, controller, costmaps, behaviours
│   ├── nav_to_pose_simple.xml           (Nav2 workspace) behaviour tree
│   └── nav2_view.rviz                   (Nav2 workspace)
└── model/
    ├── robot_with_camera.xacro          six-wheeled base with the camera mounted
    ├── camera.xacro                     D455-sized RGB-D camera
    ├── robot.gazebo                     diff-drive and sensor plugins
    └── 3d_slam_world.world              alternative test world
docs/                                    screenshots and the TF tree (tf_tree.pdf)
```

## Setup

Tested on Ubuntu 22.04 with ROS 2 Humble and Gazebo Classic 11.

```bash
sudo apt install ros-humble-desktop ros-humble-rtabmap-ros ros-humble-navigation2 \
                 ros-humble-nav2-bringup ros-humble-turtlebot3-gazebo \
                 ros-humble-gazebo-ros-pkgs ros-humble-xacro \
                 ros-humble-teleop-twist-keyboard
```

```bash
git clone https://github.com/1sznkaveesh/Mobile-Differential-Drive-Robot_SLAM.git
cd Mobile-Differential-Drive-Robot_SLAM/nav2_ws_ddmobile   # or stay at the root for the SLAM-only workspace
colcon build --symlink-install
source install/setup.bash
```

## Running

**1. Build a map.** This starts Gazebo, the robot and RTAB-Map. Drive slowly with the keyboard
and revisit places so that RTAB-Map can close loops. The map is saved to `~/.ros/rtabmap.db`.

```bash
ros2 launch mobile_dd_robot rtabmap_slam_robust.launch.py
ros2 run teleop_twist_keyboard teleop_twist_keyboard        # second terminal
rviz2 -d src/mobile_dd_robot/config/rtabmap.rviz             # optional, third terminal
```

**2. Localize in the saved map** (instead of step 1):

```bash
ros2 launch mobile_dd_robot rtabmap_localization.launch.py
```

**3. Navigate** (Nav2 workspace), with step 1 or step 2 running:

```bash
ros2 launch mobile_dd_robot navigation.launch.py
rviz2 -d src/mobile_dd_robot/config/nav2_view.rviz
```

Set a goal with **Nav2 Goal** in RViz.

## Configuration

### Robot and sensors

| | |
|---|---|
| Base | Six wheels driven by the Gazebo diff-drive plugin; wheel separation 0.7 m, wheel diameter 0.3 m |
| Odometry | Wheel odometry on `/odom`, frame `odom → body_link` |
| Camera | RGB-D, 1280 × 720 at 30 Hz, D455-sized |
| World | `turtlebot3_dqn_stage4.world` (TurtleBot3 Gazebo package) |

### RTAB-Map

- RTAB-Map takes the **wheel odometry** as its odometry input. Camera features are used to register new map nodes against earlier ones and to detect loop closures.
- `Reg/Force3DoF: true` constrains the pose graph to x, y and yaw, since the robot drives on flat ground.
- The occupancy grid is built from depth (5 cm cells), which is what Nav2 plans on.
- SLAM-only workspace: GFTT features (up to 1200 for odometry refinement, 500 for loop detection), a loop-closure threshold of 0.10, and graph optimization with a robust cost.
- Nav2 workspace: a lighter configuration (800 features, 2 Hz detection rate, default loop-closure settings) to leave CPU time for Nav2.

### Nav2

| Component | Choice |
|---|---|
| Global planner | NavFn (Dijkstra, `use_astar: false`) on the RTAB-Map `/map` |
| Controller | Regulated Pure Pursuit, 0.4 m/s |
| Local costmap | 4 × 4 m rolling window, voxel layer fed by the depth point cloud |
| Footprint and inflation | 1.1 × 0.8 m rectangle; inflation radius 0.85 m |
| Behaviour tree | Replans at 1 Hz. On failure it clears both costmaps, spins 90° and waits 5 s, retrying up to 6 times |

## Known limitations

- Simulation only; not tested on a physical robot.
- Visual SLAM drifts on featureless walls and with fast turns. Wheel odometry helps but slips are not modelled.
- The two workspaces duplicate the package. A single package with optional Nav2 launch files would be cleaner.
