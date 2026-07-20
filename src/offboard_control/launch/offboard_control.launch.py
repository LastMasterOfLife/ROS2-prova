"""
Avvia MAVROS (collegato al PX4 SITL/Gazebo) e il nodo offboard_control_node.

Presuppone che siano gia' attivi:
  - PX4 SITL + Gazebo (es. `make px4_sitl gz_x500`)
  - QGroundControl (si collega da solo alla FCU sulla porta UDP 14550,
    indipendentemente da MAVROS)

MAVROS si collega al link "API/Offboard" che PX4 apre di default in SITL
(porta locale PX4 14580, porta remota/companion 14540): per questo il
fcu_url di default e' udp://:14540@127.0.0.1:14580
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory

import os


def generate_launch_description():
    fcu_url_arg = DeclareLaunchArgument(
        "fcu_url",
        default_value="udp://:14540@127.0.0.1:14580",
        description="Link MAVLink verso PX4 SITL (porta offboard/companion)",
    )
    gcs_url_arg = DeclareLaunchArgument(
        "gcs_url",
        default_value="",
        description="Lasciato vuoto: QGroundControl si collega gia' da solo a PX4 su 14550",
    )
    rate_hz_arg = DeclareLaunchArgument(
        "rate_hz", default_value="20.0", description="Frequenza pubblicazione setpoint (Hz)"
    )
    wp_tolerance_arg = DeclareLaunchArgument(
        "wp_tolerance_m", default_value="0.3", description="Raggio di arrivo al waypoint (m)"
    )
    loop_waypoints_arg = DeclareLaunchArgument(
        "loop_waypoints", default_value="false", description="Ricomincia la sequenza da capo"
    )
    debug_arg = DeclareLaunchArgument(
        "debug",
        default_value="false",
        description="Se true, il nodo attende l'attach di un debugger (debugpy) sulla porta 5678 prima di partire",
    )

    mavros_launch = IncludeLaunchDescription(
        AnyLaunchDescriptionSource(
            os.path.join(get_package_share_directory("mavros"), "launch", "px4.launch")
        ),
        launch_arguments={
            "fcu_url": LaunchConfiguration("fcu_url"),
            "gcs_url": LaunchConfiguration("gcs_url"),
        }.items(),
    )

    offboard_node = Node(
        package="offboard_control",
        executable="offboard_control_node",
        name="offboard_control_node",
        output="screen",
        emulate_tty=True,
        parameters=[
            {
                "rate_hz": LaunchConfiguration("rate_hz"),
                "wp_tolerance_m": LaunchConfiguration("wp_tolerance_m"),
                "loop_waypoints": LaunchConfiguration("loop_waypoints"),
            }
        ],
        additional_env={"OFFBOARD_CONTROL_DEBUG": LaunchConfiguration("debug")},
    )

    return LaunchDescription(
        [
            fcu_url_arg,
            gcs_url_arg,
            rate_hz_arg,
            wp_tolerance_arg,
            loop_waypoints_arg,
            debug_arg,
            mavros_launch,
            offboard_node,
        ]
    )
