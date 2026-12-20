# shared settings - sourced by the other scripts
WS="$HOME/laterite_rover_ws"
IMAGE="laterite_rover:jazzy"
CONTAINER="laterite_sim"
# same numbers on the Jetson AND the laptop so they see each other
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-42}
export GZ_PARTITION=${GZ_PARTITION:-laterite}
# this machine's own IP on the network shared with the laptop
export GZ_IP=${GZ_IP:-$(ip route get 1.1.1.1 2>/dev/null | awk '{for(i=1;i<=NF;i++) if($i=="src") print $(i+1)}')}
[ -z "$GZ_IP" ] && export GZ_IP=$(hostname -I 2>/dev/null | awk '{print $1}')
[ -z "$GZ_IP" ] && unset GZ_IP          # let Gazebo pick if nothing was found
. /etc/os-release
if [ "$VERSION_ID" = "24.04" ]; then MODE=native; else MODE=docker; fi
