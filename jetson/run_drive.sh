#!/usr/bin/env bash
# SSH terminal 2 on the Jetson: the drive + arm commander (laterite> prompt).
. "$(dirname "$0")/common.sh"
CMD="ros2 run laterite_rover laterite_drive.py"
if [ "$MODE" = native ]; then
  source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash" && exec $CMD
else
  exec docker exec -it -e ROS_DOMAIN_ID -e GZ_PARTITION -e GZ_IP "$CONTAINER" \
    bash -lc "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && $CMD"
fi
