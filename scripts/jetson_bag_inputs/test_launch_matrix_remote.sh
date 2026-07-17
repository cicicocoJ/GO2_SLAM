#!/usr/bin/env bash
set -u
set -o pipefail

JETSON_USER="${JETSON_USER:-unitree}"
JETSON_HOST="${JETSON_HOST:-192.168.123.18}"
JETSON="${JETSON_USER}@${JETSON_HOST}"

REMOTE_WS="${REMOTE_WS:-/home/unitree/unitree-go2-slam-toolbox-main}"
REMOTE_GO2_WS="${REMOTE_GO2_WS:-/home/unitree/go2_bridge_ws}"
REMOTE_HESAI_WS="${REMOTE_HESAI_WS:-/home/unitree/hesai_ws}"

LOCAL_WS="/home/ceci/unitree-go2-slam-toolbox-main"
STAMP="$(date +%Y%m%d_%H%M%S)"
LOCAL_RESULT_DIR="${LOCAL_WS}/logs/remote_launch_matrix_${STAMP}"
REMOTE_RESULT_DIR="${REMOTE_WS}/logs/launch_matrix_remote_${STAMP}"
REMOTE_TEST_SCRIPT="/tmp/go2_test_launch_matrix_remote.sh"

mkdir -p "${LOCAL_RESULT_DIR}"

remote_exec() {
  ssh -t "${JETSON}" "$@"
}

ssh_script() {
  ssh -t "${JETSON}" 'bash -s'
}

echo "============================================================"
echo " GO2 XT-16 Jetson launch matrix remote test"
echo " Jetson: ${JETSON}"
echo " Remote WS: ${REMOTE_WS}"
echo " Local results: ${LOCAL_RESULT_DIR}"
echo " Remote results: ${REMOTE_RESULT_DIR}"
echo "============================================================"

echo ""
echo "[1] SSH check"
if ! ssh -o BatchMode=yes -t "${JETSON}" 'echo "[SSH OK] $(hostname)"; date -Ins'; then
  echo "[WARN] BatchMode SSH failed. Trying normal SSH without password injection..."
  remote_exec 'echo "[SSH OK] $(hostname)"; date -Ins' || exit 2
fi

echo ""
echo "[2] Locate launch on laptop and Jetson"
LOCAL_LAUNCH_FILE="$(find "${LOCAL_WS}/src" -name go2_xt16_bag_inputs.launch.py | head -1)"
echo "LOCAL_LAUNCH_FILE=${LOCAL_LAUNCH_FILE}"

REMOTE_LAUNCH_FILE="$(
  ssh "${JETSON}" "find '${REMOTE_WS}/src' -name go2_xt16_bag_inputs.launch.py | head -1" | tr -d '\r'
)"
if [ -z "${REMOTE_LAUNCH_FILE}" ]; then
  echo "[ERROR] Jetson launch file not found under ${REMOTE_WS}/src." >&2
  exit 3
fi

read -r REMOTE_PACKAGE_DIR REMOTE_PACKAGE_NAME < <(
  ssh "${JETSON}" "LAUNCH_FILE='${REMOTE_LAUNCH_FILE}'; PACKAGE_DIR=\$(dirname \$(dirname \"\$LAUNCH_FILE\")); PACKAGE_NAME=\$(python3 - <<PY
import xml.etree.ElementTree as ET
print(ET.parse(\"\$PACKAGE_DIR/package.xml\").getroot().findtext(\"name\"))
PY
); printf '%s %s\n' \"\$PACKAGE_DIR\" \"\$PACKAGE_NAME\"" | tr -d '\r'
)

echo "REMOTE_LAUNCH_FILE=${REMOTE_LAUNCH_FILE}"
echo "REMOTE_PACKAGE_DIR=${REMOTE_PACKAGE_DIR}"
echo "REMOTE_PACKAGE_NAME=${REMOTE_PACKAGE_NAME}"

if [ -z "${REMOTE_PACKAGE_NAME}" ]; then
  echo "[ERROR] Could not determine Jetson package name." >&2
  exit 3
fi

echo ""
echo "[3] Create remote result directory and temporary test script"
remote_exec "mkdir -p '${REMOTE_RESULT_DIR}'"

ssh "${JETSON}" "cat > '${REMOTE_TEST_SCRIPT}'" <<'REMOTE_SCRIPT'
#!/usr/bin/env bash
set -u
set -o pipefail

TEST_NAME="$1"
CLEANUP_FIRST="$2"
START_LIDAR="$3"
START_IMU="$4"
START_BRIDGE="$5"
PUBLISH_TF="$6"
PACKAGE_NAME="$7"
RESULT_ROOT="$8"

REMOTE_WS="${REMOTE_WS:-/home/unitree/unitree-go2-slam-toolbox-main}"
REMOTE_GO2_WS="${REMOTE_GO2_WS:-/home/unitree/go2_bridge_ws}"
REMOTE_HESAI_WS="${REMOTE_HESAI_WS:-/home/unitree/hesai_ws}"

TEST_DIR="${RESULT_ROOT}"
mkdir -p "${TEST_DIR}"

source_env() {
  set +u
  source "${REMOTE_WS}/scripts/env_jetson_bag_record.sh"
  set -u
}

cleanup_before() {
  echo "===== cleanup_before ${TEST_NAME} ====="
  if [ -x "${REMOTE_WS}/scripts/jetson_bag_inputs/cleanup_jetson_bag_inputs.sh" ]; then
    bash "${REMOTE_WS}/scripts/jetson_bag_inputs/cleanup_jetson_bag_inputs.sh" || true
  fi

  pkill -TERM -f "go2_xt16_bag_inputs.launch.py" || true

  sleep 3

  pgrep -af "hesai_ros_driver_node|lowstate_to_imu|twist_bridge|static_transform_publisher.*hesai_lidar" || true

  ros2 daemon stop || true
  pkill -TERM -f '/opt/ros/foxy/bin/_ros2_daemon' || true
  sleep 2
}

extract_last_rate() {
  local file="$1"
  awk '/average rate:/ {rate=$3; count++} END {if (count>0) printf "%s %d\n", rate, count; else printf "NA 0\n"}' "${file}"
}

rate_pass() {
  local rate="$1"
  local count="$2"
  local min="$3"
  local max="$4"
  python3 - "$rate" "$count" "$min" "$max" <<'PY'
import sys
try:
    rate = float(sys.argv[1])
    count = int(sys.argv[2])
    min_rate = float(sys.argv[3])
    max_rate = float(sys.argv[4])
except Exception:
    sys.exit(1)
sys.exit(0 if count >= 3 and min_rate <= rate <= max_rate else 1)
PY
}

fallback_hz() {
  local topic="$1"
  local msg_import="$2"
  local msg_class="$3"
  local seconds="$4"

  python3 - "$topic" "$msg_import" "$msg_class" "$seconds" <<'PY'
import importlib
import sys
import time

import rclpy
from rclpy.qos import QoSProfile

try:
    from rclpy.qos import QoSReliabilityPolicy as ReliabilityPolicy
except ImportError:
    from rclpy.qos import ReliabilityPolicy

topic = sys.argv[1]
msg_import = sys.argv[2]
msg_class = sys.argv[3]
duration = float(sys.argv[4])

module = importlib.import_module(msg_import)
msg_type = getattr(module, msg_class)

rclpy.init()
node = rclpy.create_node("go2_hz_fallback")
qos = QoSProfile(depth=10)
qos.reliability = ReliabilityPolicy.RELIABLE

stamps = []
printed = 0
start = time.monotonic()

def cb(_msg):
    global printed
    now = time.monotonic()
    stamps.append(now)
    if len(stamps) >= 2:
        dt = stamps[-1] - stamps[0]
        if dt > 0.0 and printed < 6:
            rate = (len(stamps) - 1) / dt
            print(f"average rate: {rate:.3f}", flush=True)
            printed += 1

node.create_subscription(msg_type, topic, cb, qos)

try:
    while rclpy.ok() and time.monotonic() - start < duration and printed < 6:
        rclpy.spin_once(node, timeout_sec=0.2)
finally:
    node.destroy_node()
    rclpy.shutdown()

if printed == 0:
    print("fallback_hz: no messages received", flush=True)
    sys.exit(1)
PY
}

cleanup_after() {
  local launch_pid="$1"
  if [ -n "${launch_pid}" ]; then
    kill -INT -- "-${launch_pid}" || true
    sleep 5
    ps -p "${launch_pid}" >/dev/null 2>&1 && kill -TERM -- "-${launch_pid}" || true
    sleep 3
  fi

  if [ -x "${REMOTE_WS}/scripts/jetson_bag_inputs/cleanup_jetson_bag_inputs.sh" ]; then
    bash "${REMOTE_WS}/scripts/jetson_bag_inputs/cleanup_jetson_bag_inputs.sh" || true
  fi
  sleep 3
}

source_env

SUMMARY_FILE="${TEST_DIR}/${TEST_NAME}_summary.txt"
LAUNCH_PID=""
ENV_FAILURE="no"
MEM_BEFORE_KB="$(awk '/MemAvailable:/ {print $2}' /proc/meminfo)"
MEM_AFTER_KB="${MEM_BEFORE_KB}"

{
  echo "# Test ${TEST_NAME}"
  echo "cleanup_first=${CLEANUP_FIRST}"
  echo "start_lidar=${START_LIDAR}"
  echo "start_imu=${START_IMU}"
  echo "start_twist_bridge=${START_BRIDGE}"
  echo "publish_lidar_tf=${PUBLISH_TF}"
  echo "package=${PACKAGE_NAME}"
  echo "started_at=$(date -Ins)"
  echo "rmw=${RMW_IMPLEMENTATION:-}"
} > "${SUMMARY_FILE}"

cleanup_before > "${TEST_DIR}/${TEST_NAME}_cleanup_before.txt" 2>&1

setsid ros2 launch "${PACKAGE_NAME}" \
  go2_xt16_bag_inputs.launch.py \
  require_time_sync:=false \
  cleanup_first:="${CLEANUP_FIRST}" \
  start_lidar:="${START_LIDAR}" \
  start_imu:="${START_IMU}" \
  start_twist_bridge:="${START_BRIDGE}" \
  publish_lidar_tf:="${PUBLISH_TF}" \
  > "${TEST_DIR}/${TEST_NAME}_launch.log" 2>&1 &

LAUNCH_PID=$!
echo "${LAUNCH_PID}" > "${TEST_DIR}/${TEST_NAME}_launch.pid"
ps -o pid,pgid,ppid,stat,cmd -p "${LAUNCH_PID}" > "${TEST_DIR}/${TEST_NAME}_launch_process.txt" 2>&1 || true

sleep 8

if [ "${START_LIDAR}" = "true" ]; then
  {
    echo "===== wait for Hesai driver process ====="
    for i in $(seq 1 45); do
      if pgrep -af "/hesai_ros_driver_node|ros2 run hesai_ros_driver hesai_ros_driver_node" >/dev/null 2>&1; then
        echo "hesai_process_ready_after_sec=${i}"
        pgrep -af "/hesai_ros_driver_node|ros2 run hesai_ros_driver hesai_ros_driver_node" || true
        break
      fi
      sleep 1
    done

    echo "===== wait for Hesai raw frames ====="
    for i in $(seq 1 20); do
      if [ -f /home/unitree/hesai_ws/logs/runtime/hesai_lidar.log ] && grep -q "raw frame:" /home/unitree/hesai_ws/logs/runtime/hesai_lidar.log; then
        echo "hesai_raw_frame_ready_after_sec=${i}"
        tail -n 5 /home/unitree/hesai_ws/logs/runtime/hesai_lidar.log || true
        break
      fi
      sleep 1
    done

    echo "===== final Hesai wait state ====="
    pgrep -af "/hesai_ros_driver_node|ros2 run hesai_ros_driver hesai_ros_driver_node" || true
  } > "${TEST_DIR}/${TEST_NAME}_hesai_wait.txt" 2>&1

  sleep 5
else
  echo "Hesai wait skipped because start_lidar=false" > "${TEST_DIR}/${TEST_NAME}_hesai_wait.txt"
fi

pgrep -af "hesai_ros_driver_node|hesai_ros_drive|lowstate_to_imu|twist_bridge|static_transform_publisher" \
  > "${TEST_DIR}/${TEST_NAME}_processes.txt" 2>&1 || true
ps -eo pid,ppid,pgid,stat,%cpu,%mem,etime,cmd \
| grep -E "hesai_ros_driver|lowstate_to_imu|twist_bridge|static_transform" \
| grep -v grep \
>> "${TEST_DIR}/${TEST_NAME}_processes.txt" || true

{
  echo "===== free -h before ros2 node list ====="
  free -h
  echo "===== _ros2_daemon before ros2 node list ====="
  pgrep -af _ros2_daemon || true
} > "${TEST_DIR}/${TEST_NAME}_ros2_cli_diag.txt" 2>&1

ros2 node list > "${TEST_DIR}/${TEST_NAME}_nodes.txt" 2>&1 || true

{
  echo "===== _ros2_daemon after ros2 node list ====="
  pgrep -af _ros2_daemon || true
} >> "${TEST_DIR}/${TEST_NAME}_ros2_cli_diag.txt" 2>&1

DAEMON_CMD="$(pgrep -af _ros2_daemon || true)"
DAEMON_RMW="none"
if echo "${DAEMON_CMD}" | grep -q -- "--rmw-implementation rmw_cyclonedds_cpp"; then
  DAEMON_RMW="rmw_cyclonedds_cpp"
elif echo "${DAEMON_CMD}" | grep -q -- "rmw_fastrtps_cpp"; then
  DAEMON_RMW="rmw_fastrtps_cpp"
  ENV_FAILURE="yes"
else
  ENV_FAILURE="unknown"
fi

if [ "${ENV_FAILURE}" != "no" ]; then
  {
    echo "[ERROR] ROS2 daemon RMW environment failure."
    echo "expected=rmw_cyclonedds_cpp"
    echo "actual=${DAEMON_RMW}"
    echo "${DAEMON_CMD}"
  } >> "${TEST_DIR}/${TEST_NAME}_ros2_cli_diag.txt"
fi

if grep -q -E "bad_alloc|Killed" "${TEST_DIR}/${TEST_NAME}_nodes.txt"; then
  {
    echo "===== free -h after ros2 node list failure ====="
    free -h
    echo "===== dmesg tail ====="
    dmesg --ctime | tail -n 100 || true
    echo "===== _ros2_daemon after failure ====="
    pgrep -af _ros2_daemon || true
  } >> "${TEST_DIR}/${TEST_NAME}_ros2_cli_diag.txt" 2>&1
fi

if [ "${ENV_FAILURE}" != "no" ]; then
  echo "Skipped because daemon RMW is not rmw_cyclonedds_cpp." > "${TEST_DIR}/${TEST_NAME}_topic_info.txt"
  echo "Skipped because daemon RMW is not rmw_cyclonedds_cpp." > "${TEST_DIR}/${TEST_NAME}_lidar_hz.txt"
  echo "Skipped because daemon RMW is not rmw_cyclonedds_cpp." > "${TEST_DIR}/${TEST_NAME}_lidar_once.txt"
  echo "Skipped because daemon RMW is not rmw_cyclonedds_cpp." > "${TEST_DIR}/${TEST_NAME}_imu_hz.txt"
else
  {
    echo "===== /lidar_points ====="
    ros2 topic info /lidar_points --verbose || true

    echo "===== /imu ====="
    ros2 topic info /imu --verbose || true

    echo "===== /tf_static ====="
    ros2 topic info /tf_static --verbose || true

    echo "===== /cmd_vel ====="
    ros2 topic info /cmd_vel --verbose || true

    echo "===== /api/sport/request ====="
    ros2 topic info /api/sport/request --verbose || true
  } > "${TEST_DIR}/${TEST_NAME}_topic_info.txt" 2>&1

  timeout 20 ros2 topic hz /lidar_points > "${TEST_DIR}/${TEST_NAME}_lidar_hz.txt" 2>&1 || true
  if ! grep -q "average rate:" "${TEST_DIR}/${TEST_NAME}_lidar_hz.txt"; then
    {
      echo "===== fallback reliable rclpy hz /lidar_points ====="
      fallback_hz /lidar_points sensor_msgs.msg PointCloud2 12
    } >> "${TEST_DIR}/${TEST_NAME}_lidar_hz.txt" 2>&1 || true
  fi

  if ros2 topic echo -h 2>&1 | grep -q -- "--qos-profile"; then
    {
      echo "mode=qos_profile_sensor_data"
      timeout 5 ros2 topic echo /lidar_points --once --qos-profile sensor_data | head -n 40
    } > "${TEST_DIR}/${TEST_NAME}_lidar_once.txt" 2>&1 || true
  else
    {
      echo "mode=foxy_compatible_default"
      timeout 5 ros2 topic echo /lidar_points --once | head -n 40
    } > "${TEST_DIR}/${TEST_NAME}_lidar_once.txt" 2>&1 || true
  fi

  if [ "${START_IMU}" = "true" ]; then
    timeout 12 ros2 topic hz /imu > "${TEST_DIR}/${TEST_NAME}_imu_hz.txt" 2>&1 || true
    if ! grep -q "average rate:" "${TEST_DIR}/${TEST_NAME}_imu_hz.txt"; then
      {
        echo "===== fallback reliable rclpy hz /imu ====="
        fallback_hz /imu sensor_msgs.msg Imu 8
      } >> "${TEST_DIR}/${TEST_NAME}_imu_hz.txt" 2>&1 || true
    fi
  else
    echo "IMU test skipped because start_imu=false" > "${TEST_DIR}/${TEST_NAME}_imu_hz.txt"
  fi
fi

{
  for i in 1 2 3 4 5; do
    date -Ins
    ss -lun | grep ':2368' || true
    sleep 1
  done
  sudo -n ss -lunp | grep ':2368' || true
} > "${TEST_DIR}/${TEST_NAME}_udp.txt" 2>&1 || true

{
  free -h
  uptime
  ps -eo pid,ppid,stat,%cpu,%mem,rss,etime,cmd \
  | grep -E "_ros2_daemon|hesai_ros_driver|lowstate_to_imu|twist_bridge|static_transform" \
  | grep -v grep || true
} > "${TEST_DIR}/${TEST_NAME}_resources.txt" 2>&1

MEM_AFTER_KB="$(awk '/MemAvailable:/ {print $2}' /proc/meminfo)"
MEM_DROP_KB=$((MEM_BEFORE_KB - MEM_AFTER_KB))
if [ "${MEM_DROP_KB}" -lt 0 ]; then
  MEM_DROP_KB=0
fi
MEM_ABNORMAL="no"
if [ "${MEM_DROP_KB}" -gt 1048576 ]; then
  MEM_ABNORMAL="yes"
fi

BAD_ALLOC="no"
if grep -q -E "bad_alloc|Killed" \
  "${TEST_DIR}/${TEST_NAME}_nodes.txt" \
  "${TEST_DIR}/${TEST_NAME}_topic_info.txt" \
  "${TEST_DIR}/${TEST_NAME}_lidar_hz.txt" \
  "${TEST_DIR}/${TEST_NAME}_imu_hz.txt" 2>/dev/null; then
  BAD_ALLOC="yes"
fi

if [ -f /home/unitree/hesai_ws/logs/runtime/hesai_lidar.log ]; then
  tail -n 150 /home/unitree/hesai_ws/logs/runtime/hesai_lidar.log > "${TEST_DIR}/${TEST_NAME}_hesai_log.txt"
else
  echo "Hesai log file not found." > "${TEST_DIR}/${TEST_NAME}_hesai_log.txt"
fi

read -r LIDAR_RATE LIDAR_RATE_LINES < <(extract_last_rate "${TEST_DIR}/${TEST_NAME}_lidar_hz.txt")
read -r IMU_RATE IMU_RATE_LINES < <(extract_last_rate "${TEST_DIR}/${TEST_NAME}_imu_hz.txt")

LIDAR_PUBLISHER="no"
grep -A8 "===== /lidar_points =====" "${TEST_DIR}/${TEST_NAME}_topic_info.txt" | grep -q "Publisher count: [1-9]" && LIDAR_PUBLISHER="yes"

UDP_2368="no"
grep -q ':2368' "${TEST_DIR}/${TEST_NAME}_udp.txt" && UDP_2368="yes"

HESAI_PROC_COUNT="$(grep -c 'hesai_ros_driver' "${TEST_DIR}/${TEST_NAME}_processes.txt" || true)"

CONCLUSION="FAIL"
if [ "${START_LIDAR}" = "true" ] && [ "${LIDAR_PUBLISHER}" = "yes" ] && rate_pass "${LIDAR_RATE}" "${LIDAR_RATE_LINES}" 4.0 8.0; then
  if [ "${START_IMU}" = "true" ]; then
    if rate_pass "${IMU_RATE}" "${IMU_RATE_LINES}" 15.0 25.0; then
      CONCLUSION="PASS"
    fi
  else
    CONCLUSION="PASS"
  fi
fi

if [ "${ENV_FAILURE}" != "no" ] || [ "${MEM_ABNORMAL}" = "yes" ] || [ "${BAD_ALLOC}" = "yes" ]; then
  CONCLUSION="FAIL"
fi

{
  echo "finished_at=$(date -Ins)"
  echo "lidar_publisher=${LIDAR_PUBLISHER}"
  echo "lidar_rate=${LIDAR_RATE}"
  echo "lidar_average_rate_lines=${LIDAR_RATE_LINES}"
  echo "imu_rate=${IMU_RATE}"
  echo "imu_average_rate_lines=${IMU_RATE_LINES}"
  echo "udp_2368=${UDP_2368}"
  echo "hesai_process_count=${HESAI_PROC_COUNT}"
  echo "daemon_rmw=${DAEMON_RMW}"
  echo "env_failure=${ENV_FAILURE}"
  echo "mem_available_before_kb=${MEM_BEFORE_KB}"
  echo "mem_available_after_kb=${MEM_AFTER_KB}"
  echo "mem_drop_kb=${MEM_DROP_KB}"
  echo "mem_abnormal=${MEM_ABNORMAL}"
  echo "bad_alloc=${BAD_ALLOC}"
  echo "conclusion=${CONCLUSION}"
} >> "${SUMMARY_FILE}"

cleanup_after "${LAUNCH_PID}" > "${TEST_DIR}/${TEST_NAME}_cleanup_after.txt" 2>&1

exit 0
REMOTE_SCRIPT

remote_exec "chmod +x '${REMOTE_TEST_SCRIPT}'"

echo ""
echo "[4] Run matrix tests on Jetson"
declare -a ALL_TESTS=(
  "A true true false false false"
  "B true true true false false"
  "C true true true true false"
  "D true true true true true"
)
TEST_MATRIX="${TEST_MATRIX:-A B C D}"
declare -a TESTS=()

for test_name in ${TEST_MATRIX}; do
  found=0
  for test_spec in "${ALL_TESTS[@]}"; do
    if [ "${test_spec%% *}" = "${test_name}" ]; then
      TESTS+=("${test_spec}")
      found=1
      break
    fi
  done
  if [ "${found}" = "0" ]; then
    echo "[ERROR] Unknown test name in TEST_MATRIX: ${test_name}" >&2
    exit 4
  fi
done

for test_spec in "${TESTS[@]}"; do
  read -r TEST_NAME CLEANUP_FIRST START_LIDAR START_IMU START_BRIDGE PUBLISH_TF <<< "${test_spec}"
  echo ""
  echo "===== Running ${TEST_NAME} ====="
  ssh -t "${JETSON}" \
    "REMOTE_WS='${REMOTE_WS}' REMOTE_GO2_WS='${REMOTE_GO2_WS}' REMOTE_HESAI_WS='${REMOTE_HESAI_WS}' '${REMOTE_TEST_SCRIPT}' '${TEST_NAME}' '${CLEANUP_FIRST}' '${START_LIDAR}' '${START_IMU}' '${START_BRIDGE}' '${PUBLISH_TF}' '${REMOTE_PACKAGE_NAME}' '${REMOTE_RESULT_DIR}'"
done

echo ""
echo "[5] Build remote summary.md"
ssh -t "${JETSON}" "RESULT_DIR='${REMOTE_RESULT_DIR}' bash -s" <<'REMOTE_SUMMARY'
set -u
set -o pipefail

cd "${RESULT_DIR}" || exit 1

summary_value() {
  local test="$1"
  local key="$2"
  grep "^${key}=" "${test}_summary.txt" 2>/dev/null | tail -1 | cut -d= -f2- || true
}

{
  echo "# GO2 XT-16 bag input launch matrix"
  echo ""
  echo "result_dir=${RESULT_DIR}"
  echo "generated_at=$(date -Ins)"
  echo ""
  echo "| 测试 | daemon RMW | LiDAR publisher | LiDAR Hz | average rate行数 | IMU Hz | UDP 2368 | Mem drop KB | bad_alloc | 结论 |"
  echo "|---|---|---:|---:|---:|---:|---:|---:|---:|---|"
  for t in A B C D; do
    echo "| ${t} | $(summary_value "$t" daemon_rmw) | $(summary_value "$t" lidar_publisher) | $(summary_value "$t" lidar_rate) | $(summary_value "$t" lidar_average_rate_lines) | $(summary_value "$t" imu_rate) | $(summary_value "$t" udp_2368) | $(summary_value "$t" mem_drop_kb) | $(summary_value "$t" bad_alloc) | $(summary_value "$t" conclusion) |"
  done
  echo ""
  A="$(summary_value A conclusion)"
  B="$(summary_value B conclusion)"
  C="$(summary_value C conclusion)"
  D="$(summary_value D conclusion)"
  echo "## 自动分析"
  if [ "$A" != "PASS" ]; then
    echo "A 失败：重点检查 cleanup_first、LiDAR 启动竞态或偶发残留。"
  elif [ "$B" != "PASS" ]; then
    echo "A 正常、B 失败：重点怀疑 lowstate_to_imu、DDS 资源竞争或 CPU/线程问题。"
  elif [ "$C" != "PASS" ]; then
    echo "A、B 正常，C 失败：重点怀疑 go2_twist_bridge。"
  elif [ "$D" != "PASS" ]; then
    echo "A、B、C 正常，D 失败：重点怀疑 static_transform_publisher 或启动时序。"
  else
    echo "A～D 全部正常：完整 D 可再连续运行 3 次，每次监测 LiDAR 20 秒；重点判断是否是旧进程残留或偶发启动竞态。"
  fi
} > summary.md

cat summary.md
REMOTE_SUMMARY

echo ""
echo "[6] Copy exact remote result directory back to laptop"
rsync -avh --info=progress2 \
  "${JETSON}:${REMOTE_RESULT_DIR}/" \
  "${LOCAL_RESULT_DIR}/"

echo ""
echo "REMOTE_RESULT_DIR=${REMOTE_RESULT_DIR}"
echo "LOCAL_RESULT_DIR=${LOCAL_RESULT_DIR}"
echo "SUMMARY=${LOCAL_RESULT_DIR}/summary.md"

echo ""
cat "${LOCAL_RESULT_DIR}/summary.md" 2>/dev/null || true
