#!/usr/bin/env bash
set -eo pipefail
cd "$(dirname "$0")"
if [[ $(dpkg --print-architecture) != amd64 || $(. /etc/os-release; echo "$VERSION_ID") != 22.04 ]]; then
  echo '此包针对 Ubuntu 22.04 amd64 + ROS 2 Humble。' >&2; exit 2
fi
if [[ "$PWD" =~ [[:space:]:] ]]; then echo '请解压至无空格和冒号的目录。' >&2; exit 2; fi
export FASTLIO_BUILDING=1
source ./env.bash
command -v colcon >/dev/null || { echo '请先运行 bash install_deps.sh'; exit 1; }
sha256sum -c vendor/gtsam.sha256
dpkg-deb -x vendor/ros-humble-gtsam_*.deb .deps
export CMAKE_BUILD_PARALLEL_LEVEL="${JOBS:-2}"
export MAKEFLAGS="-j$CMAKE_BUILD_PARALLEL_LEVEL"
targets=(src/FAST-LIO-SAM src/FAST-LIO-SAM/interfaces/livox_ros_driver2)
case "${1:-}" in
  --core-only) ;;
  "") targets+=(sensors) ;;
  *) echo 'bash build.sh [--core-only]' >&2; exit 2 ;;
esac
colcon build --base-paths "${targets[@]}" --executor sequential \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release \
    "-DGTSAM_DIR=$gtsam_prefix/lib/cmake/GTSAM" -DPython3_EXECUTABLE=/usr/bin/python3
unset FASTLIO_BUILDING
source ./env.bash
for tool in fastlio_mapping pcd_to_ikdtree_bin; do
  exe="$PWD/install/fast_lio_sam/lib/fast_lio_sam/$tool"
  test -x "$exe"
  libs="$(ldd "$exe")"
  if grep -F 'not found' <<<"$libs"; then echo '缺少上面的动态链接库'; exit 1; fi
done
if [[ "${1:-}" != --core-only ]]; then
  test -x install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node
  grep -q -- '-DPOINT_TYPE_XYZIRT ' build/rslidar_sdk/CMakeFiles/rslidar_sdk_node.dir/flags.make
fi
echo '编译及动态链接检查通过。执行 bash run.sh help 查看命令。'
