# Kinect v1 ROS 2 workspace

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

The adapter uses the current RGB calibration, RGB8 images, and 16-bit registered depth in millimeters. The depth registration and synchronization accuracy are not verified; `Stereo.b: 0.075` is an initial Kinect baseline and must be validated. The current driver stamps publication time, so the timestamp tolerance is not a measurement of acquisition synchronization. The adapter only processes images and opens ORB-SLAM3's viewer; it does not yet publish poses or TF.

From the container, build the pinned ORB-SLAM3 and Pangolin sources, vocabulary and ROS package:

```bash
cd /workspaces/SLAM-system
./scripts/build_orb_slam3.sh
source /opt/ros/jazzy/setup.bash
cd ros2_ws
colcon build --packages-select kinect_orb_slam3 --symlink-install
source install/setup.bash
```

With the Kinect node already running, start the experimental adapter in a separate terminal:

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
