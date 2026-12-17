# Bash only. No pre-existing ROS overlay required.
FASTLIO_ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd -P)"
export FASTLIO_ROOT
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo '未找到 ROS 2 Humble，请先运行 bash install_deps.sh' >&2
  return 1
fi
export PATH="/usr/bin:/bin:$PATH"
source /opt/ros/humble/setup.bash
gtsam_prefix="$FASTLIO_ROOT/.deps/opt/ros/humble"
export LD_LIBRARY_PATH="$gtsam_prefix/lib/x86_64-linux-gnu:$gtsam_prefix/lib:${LD_LIBRARY_PATH:-}"
export CMAKE_PREFIX_PATH="$gtsam_prefix${CMAKE_PREFIX_PATH:+:$CMAKE_PREFIX_PATH}"
if [[ -f "$FASTLIO_ROOT/install/local_setup.bash" && "${FASTLIO_BUILDING:-0}" != 1 ]]; then
  source "$FASTLIO_ROOT/install/local_setup.bash"
fi
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID="${FASTLIO_DOMAIN:-114}"
