#!/usr/bin/env bash

_go2_jetson_env_return() {
  if [ "${BASH_SOURCE[0]}" != "$0" ]; then
    return "$1"
  fi
  exit "$1"
}

# ROS setup files may reference unset variables. Keep this script source-safe
# even when the caller uses `set -u`.
_go2_jetson_env_had_nounset=0
case "$-" in
  *u*) _go2_jetson_env_had_nounset=1 ;;
esac

set +u
source /opt/ros/foxy/setup.bash

[ -f /home/unitree/go2_bridge_ws/install/setup.bash ] && \
  source /home/unitree/go2_bridge_ws/install/setup.bash

[ -f /home/unitree/hesai_ws/install/setup.bash ] && \
  source /home/unitree/hesai_ws/install/setup.bash

[ -f /home/unitree/unitree-go2-slam-toolbox-main/install/setup.bash ] && \
  source /home/unitree/unitree-go2-slam-toolbox-main/install/setup.bash

if [ "${_go2_jetson_env_had_nounset}" = "1" ]; then
  set -u
else
  set +u
fi

export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
unset FASTRTPS_DEFAULT_PROFILES_FILE

# Match the Jetson Hesai startup script by default. If the caller already
# provided a valid CycloneDDS URI, keep it.
if [ -z "${CYCLONEDDS_URI:-}" ]; then
  export CYCLONEDDS_URI='<CycloneDDS><Domain>
    <General>
      <NetworkInterfaceAddress>eth0</NetworkInterfaceAddress>
    </General>
  </Domain></CycloneDDS>'
fi

echo "============================================================"
echo " Jetson GO2 XT-16 bag recording environment"
echo "============================================================"
echo "ROS_DISTRO=${ROS_DISTRO:-}"
echo "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION:-}"
echo "CYCLONEDDS_URI=${CYCLONEDDS_URI:-}"
echo "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-}"
echo "ROS_LOCALHOST_ONLY=${ROS_LOCALHOST_ONLY:-}"

if ! ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1; then
  echo "[ERROR] rmw_cyclonedds_cpp is not available in the sourced Jetson environment." >&2
  _go2_jetson_env_return 2
fi

echo "[OK] rmw_cyclonedds_cpp is available."
