#!/usr/bin/env bash
# One-time setup on the Jetson. Run:  bash ~/laterite_rover_ws/jetson/setup_jetson.sh
set -e
. "$(dirname "$0")/common.sh"
echo "Jetson OS: $PRETTY_NAME  ->  using $MODE mode"
echo "Free disk: $(df -h "$HOME" | awk 'NR==2{print $4}')   RAM: $(free -h | awk '/Mem/{print $2}')"
rm -rf "$WS/build" "$WS/install" "$WS/log"          # never reuse the laptop's (x86) build
if [ "$MODE" = native ]; then
  sudo apt update
  sudo apt install -y ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
       ros-jazzy-joint-trajectory-controller ros-jazzy-xacro ros-jazzy-robot-state-publisher \
       python3-colcon-common-extensions
  source /opt/ros/jazzy/setup.bash
  cd "$WS" && colcon build --symlink-install
else
  command -v docker >/dev/null || { echo "Docker missing: sudo apt install -y docker.io && sudo usermod -aG docker $USER  (then log out/in)"; exit 1; }
  docker build -t "$IMAGE" "$(dirname "$0")"
  docker run --rm -v "$WS":/ws "$IMAGE" bash -lc 'source /opt/ros/jazzy/setup.bash && cd /ws && colcon build --symlink-install'
fi
echo "Setup done. Start the simulation with:  bash $WS/jetson/run_sim.sh"
