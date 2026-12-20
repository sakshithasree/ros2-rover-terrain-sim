#!/usr/bin/env bash
# Run on the LAPTOP (not over SSH): opens the Gazebo window showing the sim running on the Jetson.
# The laptop needs the same laterite_rover_ws built.
WS="$HOME/laterite_rover_ws"
source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export GZ_PARTITION=${GZ_PARTITION:-laterite}
export GZ_IP=${GZ_IP:-$(ip route get 1.1.1.1 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}')}
[ -z "$GZ_IP" ] && export GZ_IP=$(hostname -I 2>/dev/null | awk '{print $1}')
[ -z "$GZ_IP" ] && unset GZ_IP
SHARE="$WS/install/laterite_rover/share"
export GZ_SIM_RESOURCE_PATH="$SHARE:$SHARE/laterite_rover/models:$GZ_SIM_RESOURCE_PATH"
pkill -9 -f "gz sim" 2>/dev/null
echo "Laptop IP ${GZ_IP:-?} - connecting to the Jetson's simulation (partition $GZ_PARTITION)..."
if [ "$1" = "rviz" ]; then
  exec rviz2      # lighter option: Add > RobotModel (topic /robot_description), Fixed Frame = odom
else
  exec gz sim -g -v 3
fi
