#!/bin/bash
echo "TASK_BEGIN_ROS2_LAUNCH"

cleanup() {
  echo "[ROS2] Arresto mavros e offboard_control_node..."
  pkill -f 'ros2 launch offboard_control' 2>/dev/null
  pkill -f 'mavros_node' 2>/dev/null
  pkill -f 'offboard_control_node' 2>/dev/null
}
trap cleanup EXIT INT TERM

source /opt/ros/humble/setup.bash
source /home/aconrado/ros2_ws/install/setup.bash
ros2 launch offboard_control offboard_control.launch.py debug:=true
