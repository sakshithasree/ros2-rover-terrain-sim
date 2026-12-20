#!/usr/bin/env bash
# SSH terminal 1 on the Jetson: start the simulation with no window.
# Uses the LITE rough world (fewer loose rocks). For the full one:  bash run_sim.sh full
. "$(dirname "$0")/common.sh"
WORLDFILE=rough_laterite_field_lite.sdf
[ "$1" = "full" ] && { WORLDFILE=rough_laterite_field.sdf; shift; }
echo "Jetson IP for the laptop: ${GZ_IP:-?}   (ROS_DOMAIN_ID=$ROS_DOMAIN_ID  GZ_PARTITION=$GZ_PARTITION)  world: $WORLDFILE"
pkill -9 -f "gz sim" 2>/dev/null; docker rm -f "$CONTAINER" >/dev/null 2>&1
if [ "$MODE" = native ]; then
  source /opt/ros/jazzy/setup.bash && source "$WS/install/setup.bash"
  exec ros2 launch laterite_rover laterite_field.launch.py headless:=true \
       world:="$WS/install/laterite_rover/share/laterite_rover/worlds/$WORLDFILE" "$@"
else
  exec docker run --rm -it --name "$CONTAINER" --net=host --ipc=host --pid=host \
    -e ROS_DOMAIN_ID -e GZ_PARTITION -e GZ_IP -v "$WS":/ws "$IMAGE" \
    bash -lc "source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash && \
      ros2 launch laterite_rover laterite_field.launch.py headless:=true \
      world:=/ws/install/laterite_rover/share/laterite_rover/worlds/$WORLDFILE $*"
fi
