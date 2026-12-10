#!/usr/bin/env bash
set -eo pipefail
WS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source "${UNITREE_ROS_SETUP:-$HOME/unitree_ros2/setup.sh}"
cd "$WS_ROOT"
CMAKE_OPTIONS=(-DCMAKE_BUILD_TYPE=Release)
if [ -d "$WS_ROOT/.deps/usr" ]; then
  ARCH_DIR="$(gcc -dumpmachine)"
  CMAKE_OPTIONS+=(-DCMAKE_PREFIX_PATH="$WS_ROOT/.deps/usr"
    -DMOSQUITTO_INCLUDE_DIR="$WS_ROOT/.deps/usr/include"
    -DMOSQUITTO_LIBRARY="$WS_ROOT/.deps/usr/lib/$ARCH_DIR/libmosquitto.so")
fi
if [ -x /usr/bin/python3 ]; then
  CMAKE_OPTIONS+=(-DPython3_EXECUTABLE=/usr/bin/python3)
fi
exec colcon build --packages-up-to wondermeet_g1_mqtt --cmake-clean-cache --cmake-args "${CMAKE_OPTIONS[@]}" "$@"
