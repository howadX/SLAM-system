#!/usr/bin/env bash
# Start the Kinect driver if necessary, then RTAB-Map and RViz.
set -eo pipefail
project_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
workspace="$project_dir/ros2_ws"
database="${RTABMAP_DATABASE:-$project_dir/data/rtabmap/kinect_z_up.db}"
source /opt/ros/jazzy/setup.bash
[[ -f "$workspace/install/setup.bash" ]] && source "$workspace/install/setup.bash"
mkdir -p "$(dirname "$database")"
children=()
cleanup() {
  trap - EXIT INT TERM
  for pid in "${children[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  for pid in "${children[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
nodes="$(timeout 8s ros2 node list --no-daemon)" || { echo 'Не удалось получить список ROS 2 узлов.' >&2; exit 1; }
if printf '%s\n' "$nodes" | grep -Fxq /kinect_orb_slam3; then
  echo 'Остановите ORB-SLAM3: он публикует конфликтующий TF для Kinect.' >&2; exit 1
fi
if printf '%s\n' "$nodes" | grep -Fxq /rtabmap/rtabmap; then
  echo 'RTAB-Map уже запущен. Остановите его перед новым запуском.' >&2; exit 1
fi
if ! printf '%s\n' "$nodes" | grep -Fxq /kinect/kinect_ros2; then
  prefix="$(ros2 pkg prefix kinect_ros2)" || { echo 'Соберите пакет kinect_ros2.' >&2; exit 1; }
  "$prefix/lib/kinect_ros2/kinect_ros2_node" --ros-args -r __ns:=/kinect \
    -p "rgb_calibration_url:=file://$project_dir/calibration/kinect-rgb-calibration/ost.yaml" &
  children+=("$!")
fi
echo 'Ожидаю кадры Kinect (до 20 секунд)...'
python3 - <<'PY'
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image

rclpy.init()
node = Node('rtabmap_kinect_startup_check')
seen = set()
subs = [node.create_subscription(Image, topic, lambda msg, name=name: seen.add(name), qos_profile_sensor_data)
        for name, topic in [('RGB', '/kinect/image_raw'), ('depth', '/kinect/depth/image_raw')]]
deadline = time.monotonic() + 20
while len(seen) < 2 and time.monotonic() < deadline:
    rclpy.spin_once(node, timeout_sec=0.2)
node.destroy_node()
rclpy.shutdown()
if len(seen) < 2:
    raise SystemExit('Нет кадров: ' + ', '.join(sorted({'RGB', 'depth'} - seen)) +
                     '. Проверьте Kinect; зависший драйвер может потребовать перезапуска.')
PY
printf 'База RTAB-Map: %s\n' "$database"
# Kinect image headers use optical axes (x right, y down, z forward).
# Give RTAB-Map a body frame with x forward, y left, z up instead.
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0 --qx -0.5 --qy 0.5 --qz -0.5 --qw 0.5 \
  --frame-id kinect_link --child-frame-id kinect_rgb &
children+=("$!")
QT_QPA_PLATFORM=xcb ros2 launch rtabmap_launch rtabmap.launch.py \
  rgb_topic:=/kinect/image_raw depth_topic:=/kinect/depth/image_raw \
  camera_info_topic:=/kinect/camera_info frame_id:=kinect_link \
  rgbd_sync:=true approx_rgbd_sync:=true approx_sync:=true \
  qos:=1 database_path:="$database" rtabmap_viz:=false rviz:=true &
children+=("$!")
set +e
wait -n "${children[@]}"
status=$?
set -e
exit "$status"
