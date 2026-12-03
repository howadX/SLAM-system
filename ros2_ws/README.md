# Kinect v1 ROS 2 workspace

## Start Kinect, ORB-SLAM3 and RViz together

Inside the dev container, from the project root:

```bash
./scripts/start_kinect_rviz.sh
```

The script loads the ROS environment, starts the Kinect driver and ORB-SLAM3 if they are not already running, waits for RGB and depth images, and opens RViz with the sparse map configuration. It reuses existing nodes without replacing them. Close its RViz window or press Ctrl+C to stop the processes started by the script; existing nodes are left running. The driver, adapter and ORB-SLAM3 must already be built as described below.

The driver is a local checkout of `fadlio/kinect_ros2` at commit `f1aafcfb36cae1f07f1a4654ebd3b70fb3b706db`, with `patches/kinect_ros2-jazzy.patch` applied. The source checkout is ignored by the parent repository; the manifest and patch record how to restore it. The upstream package declares BSD in `package.xml`; check its distribution terms before redistributing.

To restore it in a fresh checkout, from the project root inside the container:

```bash
mkdir -p ros2_ws/src
git clone https://github.com/fadlio/kinect_ros2.git ros2_ws/src/kinect_ros2
git -C ros2_ws/src/kinect_ros2 checkout f1aafcfb36cae1f07f1a4654ebd3b70fb3b706db
git -C ros2_ws/src/kinect_ros2 apply ../../patches/kinect_ros2-jazzy.patch
```

Dependencies are in `.devcontainer/Dockerfile`. The current container also has them installed for immediate use; recreate it after changes to the Dockerfile. Build and run in separate container terminals:

```bash
source /opt/ros/jazzy/setup.bash
cd /workspaces/SLAM-system/ros2_ws
colcon build --packages-select kinect_ros2 --symlink-install
source install/setup.bash
ros2 run kinect_ros2 kinect_ros2_node --ros-args -r __ns:=/kinect
```

Stop other Kinect applications before running the node. It publishes `/kinect/image_raw`, `/kinect/camera_info`, `/kinect/depth/image_raw`, and `/kinect/depth/camera_info`. The RGB timestamp fix uses host ROS time at publication, not hardware acquisition time; the two streams are not verified synchronized. Depth mode is `FREENECT_DEPTH_REGISTERED` (`16UC1`, millimeters, zero means no data), aligned by libfreenect to 640x480 RGB. Both camera info topics use RGB calibration and frame `kinect_rgb`. Set the `rgb_calibration_url` ROS parameter to a `file://` URL for the device calibration; the default is an upstream example. Validate alignment and metric behavior before use. Bundled camera calibration files are upstream examples, not calibration of this device; TF, registration and calibration persistence are not verified. Do not treat this driver as a calibrated SLAM sensor until those are addressed.

## Experimental ORB-SLAM3 RGB-D adapter

The adapter uses the current RGB calibration, RGB8 images, and 16-bit registered depth in millimeters. The depth registration and synchronization accuracy are not verified; `Stereo.b: 0.075` is an initial Kinect baseline and must be validated. The current driver stamps publication time, so the timestamp tolerance is not a measurement of acquisition synchronization. The adapter publishes the current sparse map, camera pose, path, tracking state and TF. See the RViz section below.

From the container, build the pinned ORB-SLAM3 and Pangolin sources, vocabulary and ROS package:

```bash
cd /workspaces/SLAM-system
./scripts/build_orb_slam3.sh
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select kinect_orb_slam3 --symlink-install
source install/setup.bash
```

First start the Kinect driver in its own terminal and leave it running:

```bash
source /opt/ros/jazzy/setup.bash
source /workspaces/SLAM-system/ros2_ws/install/setup.bash
ros2 run kinect_ros2 kinect_ros2_node --ros-args -r __ns:=/kinect \
  -p rgb_calibration_url:=file:///workspaces/SLAM-system/calibration/kinect-rgb-calibration/ost.yaml
```

If the driver is already running, do not start a second copy. In another terminal, start the experimental adapter:

```bash
source /opt/ros/jazzy/setup.bash
source /workspaces/SLAM-system/ros2_ws/install/setup.bash
export LD_LIBRARY_PATH=/workspaces/SLAM-system/third_party/local/lib:/workspaces/SLAM-system/third_party/ORB_SLAM3/lib:/workspaces/SLAM-system/third_party/ORB_SLAM3/Thirdparty/DBoW2/lib:/workspaces/SLAM-system/third_party/ORB_SLAM3/Thirdparty/g2o/lib:${LD_LIBRARY_PATH:-}
QT_QPA_PLATFORM=xcb PANGOLIN_WINDOW_URI=wayland:// \
  __EGL_VENDOR_LIBRARY_FILENAMES=/usr/share/glvnd/egl_vendor.d/10_nvidia.json \
  __EGL_EXTERNAL_PLATFORM_CONFIG_FILENAMES=/usr/share/egl/egl_external_platform.d/10_nvidia_wayland.json \
  __NV_DISABLE_EXPLICIT_SYNC=1 \
  ros2 run kinect_orb_slam3 rgbd_node --ros-args \
  -p vocabulary:=/workspaces/SLAM-system/third_party/ORB_SLAM3/Vocabulary/ORBvoc.txt \
  -p settings:=/workspaces/SLAM-system/ros2_ws/src/kinect_orb_slam3/config/kinect.yaml \
  -p max_delta_sec:=0.03
```

The environment settings above select NVIDIA EGL and its older Wayland platform for Pangolin. In a short test they eliminated the previously observed `Cannot create EGL surface` error, but smooth viewer operation still needs visual confirmation. `QT_QPA_PLATFORM` applies to Qt, separately from Pangolin. For headless tracking, add `-p viewer:=false`.

The ORB-SLAM3 source is GPL-3.0; check its terms before distribution. Sources and compiled artifacts under `third_party/` are ignored by Git. The build script pins ORB-SLAM3 `4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4` and Pangolin `b2346d6ba383342c835ef72e43abc3478434d16c` and applies the C++17 compatibility patch. It uses existing source directories as-is; do not assume it resets modified checkouts.


## View the SLAM map in RViz2

Run the adapter in a container terminal as shown above. To use RViz without the Pangolin window, append `-p viewer:=false` to the adapter command. In another container terminal, launch the supplied configuration:

```bash
source /opt/ros/jazzy/setup.bash
QT_QPA_PLATFORM=xcb rviz2 -d /workspaces/SLAM-system/ros2_ws/src/kinect_orb_slam3/config/slam.rviz
```

Alternatively, in the existing RViz select `map` as Fixed Frame, then add PointCloud2 `/orb_slam3/map_points`, Path `/orb_slam3/path`, and TF displays. The map is a sparse set of ORB landmarks, not a dense reconstruction. `/kinect/points` is the current depth cloud, not the SLAM map. The axes of `map` are the ORB-SLAM3 world frame initialized from the first camera view; without an IMU they are not automatically gravity-aligned.

The adapter publishes `/orb_slam3/pose` (`geometry_msgs/PoseStamped`), `/orb_slam3/path` (`nav_msgs/Path`), `/orb_slam3/map_points` (`sensor_msgs/PointCloud2`), and `/orb_slam3/tracking_state` (`std_msgs/Int32`, state 2 means tracking OK), plus dynamic TF `map -> kinect_rgb`. Pose, path and TF update only when tracking is OK. The path is capped at 2000 poses and clears on tracking loss or a change of active map; it is a live history, not a trajectory reoptimized after loop closure. The map cloud is refreshed at most once per second and can be briefly inconsistent during concurrent mapping or loop closure. On tracking loss the previously received map and TF can remain visible temporarily: check tracking state and message timestamps. The map is rebuilt in memory on each run and is not saved by this adapter.

Parameters: `map_frame`, `camera_frame`, `publish_tf` (set false if another node owns that TF), `max_path_poses` and `map_publish_period_sec`. The camera frame must match the Kinect RGB message's frame ID. Do not run two publishers for the same TF child frame.

## RTAB-Map: пробный запуск с RViz

В контейнере из корня проекта запустите:

```bash
./scripts/start_kinect_rtabmap.sh
```

Скрипт использует работающий драйвер Kinect или запускает свой с указанной в проекте калибровкой. Он запускает RGB-D одометрию, RTAB-Map и RViz штатным launch-файлом. Для завершения нажмите Ctrl+C в терминале; дайте процессам завершиться, чтобы база корректно закрылась. Драйвер, запущенный отдельно, не останавливается. ORB-SLAM3 нужно предварительно остановить во избежание конфликта TF.

База сохраняется в `data/rtabmap/kinect_z_up.db` внутри примонтированного проекта и используется повторно; каталог исключён из Git. Для отдельной сессии задайте другой путь, например `RTABMAP_DATABASE="$PWD/data/rtabmap/test2.db" ./scripts/start_kinect_rtabmap.sh`. Прежняя база `kinect.db` сохраняется без изменений: она создана с другой ориентацией базового фрейма, поэтому для проверки исправления используйте новую базу. Штатная цепочка TF — `map -> odom -> kinect_link -> kinect_rgb`. Фрейм `kinect_link` направлен X вперёд, Y влево, Z вверх; `kinect_rgb` сохраняет оптические оси X вправо, Y вниз, Z вперёд. При создании новой карты держите камеру горизонтально: без IMU ось Z карты не гарантированно выровнена по гравитации. Другой узел не должен публиковать TF с дочерним фреймом `kinect_rgb` одновременно с этим скриптом.

Для проверки медленно проведите камеру по хорошо освещённой текстурированной сцене и вернитесь к исходному ракурсу. Наблюдайте в RViz облако карты, граф и TF, а в терминале — сообщения одометрии и замыканий петель. Само появление облака не подтверждает качество совмещения. Если входящие кадры рассинхронизированы или глубина совмещена с цветом неверно, карта может двоиться; публикационные timestamps и калибровка устройства по-прежнему требуют проверки. Установка в действующем контейнере не заменяет пересборку dev container после изменения Dockerfile.

Для RViz скрипт выбирает Qt `xcb` (XWayland): в проверенном окружении режим Qt Wayland запускался с ошибкой создания окна OGRE. Во время пробного запуска RTAB-Map получал RGB-D и выдавал одометрию, а база содержала один узел; при неподвижной камере журнал также показывал недостаточно совпадений и разницу меток RGB/depth примерно 11–15 мс. Это не проверка качества карты или сшивания. Если скрипт сообщает об отсутствии кадров при работающем драйвере, остановите зависший драйвер и запустите скрипт снова.
