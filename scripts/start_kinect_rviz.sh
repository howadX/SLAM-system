#!/usr/bin/env bash
# Run inside the project dev container. Existing Kinect and SLAM nodes are reused.
set -eo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace="$project_dir/ros2_ws"
orb_dir="$project_dir/third_party/ORB_SLAM3"
calibration="$project_dir/calibration/kinect-rgb-calibration/ost.yaml"
settings="$workspace/src/kinect_orb_slam3/config/kinect.yaml"
rviz_config="$workspace/src/kinect_orb_slam3/config/slam.rviz"
vocabulary="$orb_dir/Vocabulary/ORBvoc.txt"

for required in /opt/ros/jazzy/setup.bash "$workspace/install/setup.bash" "$calibration" "$settings" "$rviz_config" "$vocabulary"; do
  if [[ ! -f "$required" ]]; then
    printf 'Не найден файл: %s\nПроверьте сборку и инструкции в ros2_ws/README.md.\n' "$required" >&2
    exit 1
  fi
done
source /opt/ros/jazzy/setup.bash
source "$workspace/install/setup.bash"
export LD_LIBRARY_PATH="$project_dir/third_party/local/lib:$orb_dir/lib:$orb_dir/Thirdparty/DBoW2/lib:$orb_dir/Thirdparty/g2o/lib${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"

kinect_prefix="$(ros2 pkg prefix kinect_ros2 2>/dev/null)" || { echo 'Пакет kinect_ros2 не найден: соберите ros2_ws.' >&2; exit 1; }
slam_prefix="$(ros2 pkg prefix kinect_orb_slam3 2>/dev/null)" || { echo 'Пакет kinect_orb_slam3 не найден: соберите ros2_ws.' >&2; exit 1; }
rviz_prefix="$(ros2 pkg prefix rviz2 2>/dev/null)" || { echo 'Пакет rviz2 не найден.' >&2; exit 1; }

children=()
cleanup() {
  trap - EXIT INT TERM
  if (( ${#children[@]} )); then
    echo 'Останавливаю процессы, запущенные этим скриптом...'
    for pid in "${children[@]}"; do kill -INT "$pid" 2>/dev/null || true; done
    for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
  fi
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

node_exists() {
  local nodes
  nodes="$(timeout 8s ros2 node list 2>/dev/null)" || { echo 'Не удалось получить список ROS 2 узлов.' >&2; return 2; }
  [[ "$(printf '%s\n' "$nodes" | awk -v node="$1" '$0 == node {print; exit}')" == "$1" ]]
}

if node_exists /kinect/kinect_ros2; then
  echo 'Использую уже запущенный драйвер Kinect.'
else
  status=$?
  (( status == 1 )) || exit "$status"
  echo 'Запускаю драйвер Kinect...'
  "$kinect_prefix/lib/kinect_ros2/kinect_ros2_node" --ros-args -r __ns:=/kinect -p "rgb_calibration_url:=file://$calibration" &
  children+=("$!")
fi

echo 'Ожидаю RGB и глубину Kinect (до 20 секунд)...'
if ! python3 - <<'PY'
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
rclpy.init()
node = Node('kinect_startup_check')
seen = set()
subscriptions = [node.create_subscription(Image, topic, lambda msg, name=name: seen.add(name), qos_profile_sensor_data)
                 for name, topic in [('RGB', '/kinect/image_raw'), ('depth', '/kinect/depth/image_raw')]]
deadline = time.monotonic() + 20
while rclpy.ok() and time.monotonic() < deadline and len(seen) < 2:
    rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_node()
rclpy.shutdown()
if len(seen) != 2:
    print('Нет кадров: ' + ', '.join(sorted({'RGB', 'depth'} - seen)), flush=True)
    raise SystemExit(1)
print('RGB и глубина поступают.', flush=True)
PY
then
  echo 'Не удалось получить потоки Kinect. Проверьте подключение и журнал драйвера.' >&2
  exit 1
fi

if node_exists /kinect_orb_slam3; then
  echo 'Использую уже запущенный адаптер ORB-SLAM3.'
else
  status=$?
  (( status == 1 )) || exit "$status"
  echo 'Запускаю ORB-SLAM3 (загрузка словаря может занять несколько секунд)...'
  "$slam_prefix/lib/kinect_orb_slam3/rgbd_node" --ros-args -p viewer:=false \
    -p "vocabulary:=$vocabulary" -p "settings:=$settings" &
  children+=("$!")
fi

echo 'Открываю RViz. Для завершения закройте окно RViz или нажмите Ctrl+C.'
QT_QPA_PLATFORM=xcb "$rviz_prefix/lib/rviz2/rviz2" -d "$rviz_config" &
rviz_pid=$!
children+=("$rviz_pid")
# A failure of any owned process ends the session rather than leaving a blank viewer.
set +e
wait -n -p ended_pid "${children[@]}"
status=$?
set -e
if [[ "$ended_pid" == "$rviz_pid" && "$status" == 0 ]]; then
  exit 0
fi
if [[ "$ended_pid" != "$rviz_pid" ]]; then
  echo 'Драйвер Kinect или адаптер ORB-SLAM3 завершился; проверьте сообщения выше.' >&2
  (( status != 0 )) || status=1
elif (( status != 0 )); then
  echo "RViz завершился с кодом $status." >&2
fi
exit "$status"
