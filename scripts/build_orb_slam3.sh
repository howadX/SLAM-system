#!/usr/bin/env bash
set -euo pipefail
root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
third="$root/third_party"
mkdir -p "$third"
if [[ ! -d "$third/Pangolin/.git" ]]; then
  git clone https://github.com/stevenlovegrove/Pangolin.git "$third/Pangolin"
  git -C "$third/Pangolin" checkout b2346d6ba383342c835ef72e43abc3478434d16c
fi
if [[ ! -d "$third/ORB_SLAM3/.git" ]]; then
  git clone https://github.com/UZ-SLAMLab/ORB_SLAM3.git "$third/ORB_SLAM3"
  git -C "$third/ORB_SLAM3" checkout 4452a3c4ab75b1cde34e5505a36ec3f9edcdc4c4
fi
if git -C "$third/ORB_SLAM3" apply --check "$root/ros2_ws/patches/orb_slam3-cxx17.patch" 2>/dev/null; then
  git -C "$third/ORB_SLAM3" apply "$root/ros2_ws/patches/orb_slam3-cxx17.patch"
elif ! git -C "$third/ORB_SLAM3" apply --reverse --check "$root/ros2_ws/patches/orb_slam3-cxx17.patch" 2>/dev/null; then
  echo "ORB-SLAM3 patch is not fully applied; check the checkout before building." >&2
  exit 1
fi
cmake -S "$third/Pangolin" -B "$third/Pangolin/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_INSTALL_PREFIX="$third/local" -DBUILD_EXAMPLES=OFF -DBUILD_TOOLS=OFF -DBUILD_PANGOLIN_PYTHON=OFF
cmake --build "$third/Pangolin/build" -j2
cmake --install "$third/Pangolin/build"
for dep in DBoW2 g2o; do
  cmake -S "$third/ORB_SLAM3/Thirdparty/$dep" -B "$third/ORB_SLAM3/Thirdparty/$dep/build" -DCMAKE_BUILD_TYPE=Release
  cmake --build "$third/ORB_SLAM3/Thirdparty/$dep/build" -j2
done
tar -xf "$third/ORB_SLAM3/Vocabulary/ORBvoc.txt.tar.gz" -C "$third/ORB_SLAM3/Vocabulary"
cmake -S "$third/ORB_SLAM3" -B "$third/ORB_SLAM3/build" -DCMAKE_BUILD_TYPE=Release -DCMAKE_PREFIX_PATH="$third/local"
cmake --build "$third/ORB_SLAM3/build" --target ORB_SLAM3 -j2
