#!/usr/bin/env bash
set -euo pipefail

echo "=== Fresh Ubuntu 24.04 + ROS 2 Jazzy Setup (8 GB RAM Optimized) ==="

if [ ! -f /opt/ros/jazzy/setup.bash ]; then
  echo "ERROR: ROS 2 Jazzy not found at /opt/ros/jazzy/setup.bash"
  exit 1
fi

set +u
source /opt/ros/jazzy/setup.bash
set -u

echo "[1/5] Checking required ROS 2 Jazzy packages..."
MISSING_PKGS=()
for pkg in \
  ros-jazzy-turtlebot3-gazebo \
  ros-jazzy-turtlebot3-teleop \
  ros-jazzy-slam-toolbox \
  ros-jazzy-rviz2 \
  python3-colcon-common-extensions; do
  if ! dpkg -s "$pkg" >/dev/null 2>&1; then
    MISSING_PKGS+=("$pkg")
  fi
done

if [ ${#MISSING_PKGS[@]} -gt 0 ]; then
  echo "Installing missing packages: ${MISSING_PKGS[*]}"
  sudo apt-get update
  sudo apt-get install -y "${MISSING_PKGS[@]}"
else
  echo "All required packages are already installed."
fi

echo "[2/5] Updating ~/.bashrc defaults..."
grep -qxF "source /opt/ros/jazzy/setup.bash" ~/.bashrc || echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
grep -qxF "export TURTLEBOT3_MODEL=burger" ~/.bashrc || echo "export TURTLEBOT3_MODEL=burger" >> ~/.bashrc
grep -qxF "export GZ_SIM_RESOURCE_PATH=\$GZ_SIM_RESOURCE_PATH:/opt/ros/jazzy/share/turtlebot3_gazebo/models" ~/.bashrc || echo "export GZ_SIM_RESOURCE_PATH=\$GZ_SIM_RESOURCE_PATH:/opt/ros/jazzy/share/turtlebot3_gazebo/models" >> ~/.bashrc
grep -qxF "source ~/ros2_ws/install/setup.bash" ~/.bashrc || echo "source ~/ros2_ws/install/setup.bash" >> ~/.bashrc
export TURTLEBOT3_MODEL=burger
export GZ_SIM_RESOURCE_PATH="${GZ_SIM_RESOURCE_PATH:-}:/opt/ros/jazzy/share/turtlebot3_gazebo/models"

echo "[3/5] Creating clean ~/ros2_ws workspace..."
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
rm -rf ~/ros2_ws/build ~/ros2_ws/install ~/ros2_ws/log ~/ros2_ws/src/wall_follower
mkdir -p ~/ros2_ws/src
cp -r "$SCRIPT_DIR/wall_follower" ~/ros2_ws/src/wall_follower
find ~/ros2_ws/src/wall_follower -name "__pycache__" -type d -exec rm -rf {} +

echo "[4/5] Building wall_follower..."
cd ~/ros2_ws
colcon build --packages-select wall_follower

echo "[5/5] Running Python tests..."
python3 -m unittest discover -s ~/ros2_ws/src/wall_follower/test -v

echo ""
echo "=== Setup Complete! ==="
echo "Run this to launch Gazebo Sim + 3D RViz2 + Live SLAM + Autonomous Wall Follower:"
echo "  source ~/ros2_ws/install/setup.bash"
echo "  ros2 launch wall_follower gazebo_slam_rviz_light.launch.py"
echo ""
echo "Or for ultra-low-RAM (~50 MB) without Gazebo:"
echo "  ros2 launch wall_follower sim_2d_wall_follower.launch.py"
