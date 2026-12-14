# TurtleBot3 Gazebo — 3D SLAM Mapping & Obstacle-Avoiding A→B Navigation (ROS 2 Jazzy)

Lightweight ROS 2 Jazzy + Gazebo Sim (`gz sim`) project for TurtleBot3 Burger on **Ubuntu 24.04**, optimized for **8 GB RAM** laptops.

Instead of running the heavy 8-server Nav2 stack (~1.5 GB RAM) on top of Gazebo + RViz2, this package provides lightweight Python ROS 2 nodes for **real-time 3D voxel mapping**, **obstacle avoidance / wall following**, and **A\* Point A → Point B navigation** directly inside RViz2.

## Features

- **`mapper_3d_node`** — Converts `slam_toolbox` `/map` into extruded 3D obstacle blocks (`/map_3d_voxels`) and discovered floor tiles (`/map_3d_floor`) in RViz2.
- **`navigator_node`** — Builds an inflated `Costmap2D` from `/map`, auto-explores while avoiding obstacles, and plans A\* paths (`/plan`) whenever you mark a target with **`2D Goal Pose`** (`/goal_pose`) or **`Publish Point`** (`/clicked_point`) in RViz2. Supports multi-point `A → B → C` waypoints (`waypoint_mode:=true`) and auto-detects `Twist` vs `TwistStamped` on `/cmd_vel`.
- **`wall_follower_node`** — Standalone obstacle avoidance & right-wall P-controller (`mode:=avoid` or `mode:=wall_follow`) with live `ros2 param set` tuning.
- **`sim_2d_node` & `sim_odom_tf_node`** — Ultra-low-RAM (~50 MB) 2D LIDAR/odom/TF simulators if you want to test without Gazebo.

## Quick Start (Ubuntu 24.04, ROS 2 Jazzy)

```bash
git clone https://github.com/gourab354/TurtleBot3-gazebo.git
cd TurtleBot3-gazebo
bash setup_ubuntu.sh
```

`setup_ubuntu.sh` installs any missing ROS 2 Jazzy dependencies (`ros-jazzy-turtlebot3-gazebo`, `ros-jazzy-slam-toolbox`, `ros-jazzy-rviz2`, `ros-jazzy-turtlebot3-teleop`, `colcon`), configures `~/.bashrc`, builds `~/ros2_ws`, and runs unit tests.

## Launch

### 1. Gazebo Sim + 3D SLAM Mapping + A→B Navigation (8 GB RAM Optimized)

```bash
source ~/.bashrc
ros2 launch wall_follower gazebo_slam_rviz_light.launch.py
```

In RViz2:
1. Wait a few seconds while the robot auto-explores and builds the **3D voxel walls + floor**.
2. Click **`2D Goal Pose`** (or **`Publish Point`**) in the top RViz2 toolbar and click anywhere on the map to navigate **A → B** while avoiding obstacles.
3. For queued multi-point waypoints (`A → B → C`):
   ```bash
   ros2 launch wall_follower gazebo_slam_rviz_light.launch.py waypoint_mode:=true
   ```

### 2. Gazebo + Wall Follower Only

```bash
ros2 launch wall_follower gazebo_wall_follower.launch.py
# Switch mode live:
ros2 param set /wall_follower mode avoid
ros2 param set /wall_follower kp 1.8
```

### 3. Ultra-Low-RAM Mode (~50 MB, No Gazebo)

```bash
ros2 launch wall_follower sim_2d_wall_follower.launch.py
```

### 4. WSL2 RAM Tip (If running Ubuntu via WSL2 on 8 GB RAM)

Cap WSL2 memory in `~/.wslconfig` on the Windows host (`memory=5GB`, `swap=4GB`) and run `LIBGL_ALWAYS_SOFTWARE=1 ros2 launch wall_follower gazebo_slam_rviz_light.launch.py` if Gazebo meshes don't appear on integrated GPU drivers.

## Tests

```bash
python3 -m unittest discover -s wall_follower/test -v
```
