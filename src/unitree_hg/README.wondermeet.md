# Unitree message compatibility overlay

Copied from the existing Unitree ROS2 package at
/home/yixiao/unitree_ros2/cyclonedds_ws/src/unitree/unitree_hg on 2026-11-17.
Original package metadata declares BSD 3-Clause. Existing message definitions
are preserved. The only added message is msg/SportModeState.msg, and CMakeLists.txt
registers it for generation. No vendor control code is modified.

Definition verified against official G1 high-level services documentation:
https://support.unitree.com/home/zh/G1_developer/sport_services_interface

uint32 fsm_id; uint32 fsm_mode; uint32 task_id; float32 task_time.

This overlay must stay compatible with the underlying Unitree package used by
the robot. When upgrading vendor messages compare layouts; do not blindly replace
the vendor workspace. It is built and sourced only in WonderMeet's workspace.
