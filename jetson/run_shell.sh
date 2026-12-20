#!/usr/bin/env bash
# Any extra SSH terminal on the Jetson with ROS ready (ros2 topic list, ros2 control list_controllers, gz stats ...)
. "$(dirname "$0")/common.sh"
if [ "$MODE" = native ]; then
  exec bash --rcfile <(echo "source ~/.bashrc; source /opt/ros/jazzy/setup.bash; source $WS/install/setup.bash")
else
  exec docker exec -it -e ROS_DOMAIN_ID -e GZ_PARTITION -e GZ_IP "$CONTAINER" bash
fi
