#!/usr/bin/env bash
set -Eeo pipefail

WS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"

# 防止重复启动整套 G1 服务。
exec 9>"$WS_ROOT/.g1_services.lock"
if ! flock -n 9; then
  echo "WonderMeet G1 服务已在运行。" >&2
  exit 1
fi

UNITREE_SETUP="${UNITREE_ROS_SETUP:-$HOME/unitree_ros2/setup.sh}"
if [ ! -f "$UNITREE_SETUP" ]; then
  echo "找不到宇树 ROS2 环境：$UNITREE_SETUP；请设置 UNITREE_ROS_SETUP" >&2
  exit 1
fi

source "$UNITREE_SETUP"

if [ ! -f "$WS_ROOT/install/setup.bash" ]; then
  echo "找不到 $WS_ROOT/install/setup.bash，请先编译工作区。" >&2
  exit 1
fi

source "$WS_ROOT/install/setup.bash"

# g1_control.launch.py 默认使用 $HOME/unitree_sdk2-main；也可以在启动前
# 通过 UNITREE_SDK2_ROOT 指定其他 SDK2 目录。
export UNITREE_SDK2_ROOT="${UNITREE_SDK2_ROOT:-$HOME/unitree_sdk2-main}"

ARCH="$(uname -m)"
SDK_DDS_DIR="$UNITREE_SDK2_ROOT/thirdparty/lib/$ARCH"
if [ ! -f "$SDK_DDS_DIR/libddsc.so" ] || [ ! -f "$SDK_DDS_DIR/libddscxx.so" ]; then
  echo "找不到 Unitree SDK2 的 $ARCH DDS 库：$SDK_DDS_DIR" >&2
  echo "请设置正确的 UNITREE_SDK2_ROOT。" >&2
  exit 1
fi

pids=()

cleanup() {
  trap - EXIT INT TERM
  if [ "${#pids[@]}" -gt 0 ]; then
    kill -TERM "${pids[@]}" 2>/dev/null || true
    wait "${pids[@]}" 2>/dev/null || true
  fi
}

trap 'exit 130' INT
trap 'exit 143' TERM
trap cleanup EXIT

echo "启动 wondermeet_g1_mqtt ..."
ros2 launch wondermeet_g1_mqtt g1_mqtt.launch.py "$@" &
pids+=("$!")

echo "启动 wondermeet_g1_control ..."
ros2 launch wondermeet_g1_control g1_control.launch.py "$@" &
pids+=("$!")

# 任意一个 launch 退出时，停止另一个；交给 systemd 时可由其统一重启。
set +e
wait -n "${pids[@]}"
status=$?
set -e

echo "有一个 launch 进程已经退出，正在停止全部 G1 服务。" >&2
if [ "$status" -eq 0 ]; then
  status=1
fi
exit "$status"
