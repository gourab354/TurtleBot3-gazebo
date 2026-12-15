# TurtleBot3 Gazebo — 3D SLAM Mapping & Obstacle-Avoiding A→B Navigation (ROS 2 Jazzy)

Lightweight **ROS 2 Jazzy + Gazebo Sim (`gz sim`) + RViz2** project for TurtleBot3 Burger on **Ubuntu 24.04**, specifically engineered to run smoothly on **8 GB RAM** laptops.

Instead of running the heavy 8-server Nav2 stack (~1.5 GB RAM) on top of Gazebo + RViz2, this package uses lightweight Python ROS 2 nodes for **real-time 3D voxel SLAM mapping**, **autonomous obstacle avoidance / wall following**, and **A\* Point A → Point B navigation** directly from RViz2.

## Live Demo Screenshots

### 1. Real-Time 3D Voxel Mapping in RViz2
*`mapper_3d_node` extrudes `slam_toolbox` `/map` into 3D walls (`/map_3d_voxels`) and discovered floor tiles (`/map_3d_floor`) as the TurtleBot3 explores.*

![Real-Time 3D Voxel Mapping in RViz2](docs/images/rviz_3d_mapping.jpg)

### 2. Gazebo Sim World (TurtleBot3 Burger)
*Gazebo Sim (`gz sim`) running the TurtleBot3 World with 360° LIDAR physics and automatic `TURTLEBOT3_MODEL` / `GZ_SIM_RESOURCE_PATH` setup.*

![TurtleBot3 Burger in Gazebo Sim](docs/images/gazebo_world.jpg)

### 3. Autonomous Exploration & Point A → Point B Navigation
*`navigator_node` transitions seamlessly from `AutoExplore` (`FOLLOW_WALL` / `TURN_LEFT`) to `NAVIGATING` → `GOAL_REACHED` whenever you mark a goal in RViz2.*

![A to B Navigation Logs and RViz2](docs/images/navigation_logs.jpg)

---

## Nodes & Architecture

- **`mapper_3d_node`** — Converts `slam_toolbox` `/map` into extruded 3D obstacle voxels (`/map_3d_voxels`) and discovered floor tiles (`/map_3d_floor`) in RViz2.
- **`navigator_node`** — Builds an inflated `Costmap2D` from `/map`, auto-explores while avoiding obstacles, plans A\* paths (`/plan`) whenever you mark a target via **`2D Goal Pose`** (`/goal_pose`) or **`Publish Point`** (`/clicked_point`), and tracks paths with Regulated Pure Pursuit + live `/scan` obstacle guarding. Automatically detects `Twist` vs `TwistStamped` on `/cmd_vel`.
- **`wall_follower_node`** — Standalone obstacle avoidance & right-wall P-controller (`mode:=avoid` or `mode:=wall_follow`) with live `ros2 param set` tuning.
- **`sim_2d_node` & `sim_odom_tf_node`** — Ultra-low-RAM (~50 MB) 2D LIDAR/odom/TF simulators for testing without Gazebo.

---

## How to Run the Project (Ubuntu 24.04 / ROS 2 Jazzy)

### 1. Clone & One-Command Setup

```bash
git clone https://github.com/gourab354/TurtleBot3-gazebo.git
cd TurtleBot3-gazebo
bash setup_ubuntu.sh
```

`setup_ubuntu.sh` automatically:
- Installs missing ROS 2 Jazzy dependencies (`ros-jazzy-turtlebot3-gazebo`, `ros-jazzy-turtlebot3-teleop`, `ros-jazzy-slam-toolbox`, `ros-jazzy-rviz2`, `python3-colcon-common-extensions`)
- Configures `~/.bashrc` (`ROS 2 Jazzy`, `TURTLEBOT3_MODEL=burger`, `GZ_SIM_RESOURCE_PATH`)
- Builds `wall_follower` in `~/ros2_ws` and runs the unit test suite

### 2. Launch Gazebo + 3D SLAM + Obstacle-Avoiding A→B Navigation

```bash
source ~/.bashrc
ros2 launch wall_follower gazebo_slam_rviz_light.launch.py
```

### 3. Mark Point A → Point B in RViz2

1. Wait a few seconds while the robot auto-explores, avoids obstacles, and builds the **3D blue voxel walls + floor**.
2. Click **`2D Goal Pose`** (or **`Publish Point`**) in the top RViz2 toolbar and click anywhere on the map — the robot computes a green **A\*** path (`/plan`) and drives from its current position to your marked goal while avoiding obstacles.
3. For queued multi-point waypoints (`A → B → C`):
   ```bash
   ros2 launch wall_follower gazebo_slam_rviz_light.launch.py waypoint_mode:=true
   ```

---

## Other Launch Modes

- **Gazebo + Wall Follower Only:**
  ```bash
  ros2 launch wall_follower gazebo_wall_follower.launch.py
  # Tune parameters live:
  ros2 param set /wall_follower mode avoid
  ros2 param set /wall_follower kp 1.8
  ```
- **Ultra-Low-RAM Mode (~50 MB, No Gazebo):**
  ```bash
  ros2 launch wall_follower sim_2d_wall_follower.launch.py
  ```

---

## Tips for 8 GB RAM / WSL2 Laptops

- If running Ubuntu via **WSL2 on Windows**, cap WSL2 memory in `C:\Users\<username>\.wslconfig` (`memory=5GB`, `swap=4GB`) and run `wsl --shutdown` once before launching.
- In Gazebo's **Entity Tree**, right-click **`burger` → `Move To`** (or **`Follow`**) if the camera isn't focused on the robot.
- If Gazebo 3D meshes don't render on integrated GPU drivers in WSL2, run:
  ```bash
  LIBGL_ALWAYS_SOFTWARE=1 ros2 launch wall_follower gazebo_slam_rviz_light.launch.py
  ```

## Tests

```bash
python3 -m unittest discover -s wall_follower/test -v
```
