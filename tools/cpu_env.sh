# source me: clean DDS env for CPU/fake tests (normal host shell). Usage: source cpu_env.sh [DOMAIN]
source /opt/ros/jazzy/setup.bash
source "${WS:-$HOME/rokey_moveit_ws.YvsIgT}/install/local_setup.bash"
unset CYCLONEDDS_URI ROS_STATIC_PEERS FASTRTPS_DEFAULT_PROFILES_FILE FASTDDS_DEFAULT_PROFILES_FILE
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID="${1:-182}"
