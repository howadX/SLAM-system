# SLAM-system

C++20 development foundation using ROS 2 Jazzy in a Dev Container. This is a starting point, not a SLAM implementation.

## Start

Open this directory in Zed (`zeditor .`) and select **Open in Container**, or use **Project: Open Remote → Connect Dev Container**. Docker must be running. The source tree is bind-mounted; generated build files are ignored by Git. After changing the container configuration, stop the old container and reopen the project in a newly built one.

In the container terminal, or using the corresponding Zed tasks:

```bash
cmake --preset debug
cmake --build --preset debug
ctest --preset debug
./build/debug/slam_demo
```

The `asan` and `tsan` presets provide separate sanitizer builds and tests. The `profile` preset creates an optimized build with debug symbols. The `.clangd` configuration points to the debug compilation database, so configure the debug preset before using clangd. ROS Jazzy is sourced in interactive bash shells; noninteractive commands can run `source /opt/ros/jazzy/setup.bash` explicitly. ROS packages, camera devices, GPU and GUI access are not configured.

The base image is pinned by digest, but apt packages are not pinned: rebuilding later can change their versions. The placeholder test checks only the starter library; it does not validate SLAM behavior.
