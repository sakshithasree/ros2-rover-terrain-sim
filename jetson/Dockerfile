# ROS 2 Jazzy + Gazebo Harmonic for Jetson (arm64). Used when the Jetson runs Ubuntu 22.04 (JetPack 6).
FROM ros:jazzy-ros-base
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-ros-gz ros-jazzy-gz-ros2-control ros-jazzy-ros2-controllers \
      ros-jazzy-joint-trajectory-controller ros-jazzy-xacro ros-jazzy-robot-state-publisher \
      python3-colcon-common-extensions iproute2 \
    && rm -rf /var/lib/apt/lists/*
RUN echo 'source /opt/ros/jazzy/setup.bash' >> /root/.bashrc && \
    echo '[ -f /ws/install/setup.bash ] && source /ws/install/setup.bash' >> /root/.bashrc
WORKDIR /ws
