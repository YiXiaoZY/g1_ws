#!/usr/bin/env bash
set -eo pipefail
WS_ROOT="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
source /opt/ros/"${ROS_DISTRO:-humble}"/setup.bash
source "$WS_ROOT/install/setup.bash"
exec "$WS_ROOT/install/wondermeet_g1_mqtt/lib/wondermeet_g1_mqtt/mqtt_receiver_node"
