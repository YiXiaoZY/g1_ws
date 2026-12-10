import os
import platform
from pathlib import Path

from ament_index_python.packages import (
    get_package_prefix,
    get_package_share_directory,
)
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    package_name = "wondermeet_g1_control"

    package_prefix = Path(get_package_prefix(package_name))
    package_share = Path(get_package_share_directory(package_name))

    executable = (
        package_prefix
        / "lib"
        / package_name
        / "g1_control_node"
    )

    default_config = (
        package_share
        / "config"
        / "g1.yaml"
    )

    sdk_root = Path(
        os.environ.get(
            "UNITREE_SDK2_ROOT",
            str(Path.home() / "unitree_sdk2-main"),
        )
    )

    architecture = platform.machine()

    unitree_dds_library_path = (
        sdk_root
        / "thirdparty"
        / "lib"
        / architecture
    )

    current_library_path = os.environ.get(
        "LD_LIBRARY_PATH",
        "",
    )

    if current_library_path:
        control_library_path = (
            f"{unitree_dds_library_path}:"
            f"{current_library_path}"
        )
    else:
        control_library_path = str(
            unitree_dds_library_path
        )

    return LaunchDescription([
        DeclareLaunchArgument(
            "config",
            default_value=str(default_config),
            description="G1 MQTT control configuration file",
        ),

        ExecuteProcess(
            cmd=[
                str(executable),
                LaunchConfiguration("config"),
            ],
            additional_env={
                # Unitree DDS 必须位于 ROS 2 DDS 之前。
                "LD_LIBRARY_PATH": control_library_path,
            },
            output="screen",
            emulate_tty=True,
            sigterm_timeout="5",
            sigkill_timeout="5",
        ),
    ])