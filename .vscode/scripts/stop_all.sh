#!/bin/bash
# Termina forzatamente tutto lo stack: PX4 SITL, Gazebo, QGroundControl,
# mavros e offboard_control_node. Usare quando il semplice stop del task
# da VSCode non basta (es. processi Gazebo riparentati).
echo "Arresto forzato di tutto lo stack..."

pkill -9 -f 'build/px4_sitl_default/bin/px4'
pkill -9 -f 'gz sim'
pkill -9 -f QGroundControl
pkill -9 -f 'mavros_node'
pkill -9 -f 'offboard_control_node'
pkill -9 -f 'ros2 launch offboard_control'
pkill -9 -f '.vscode/scripts/start_px4.sh'
pkill -9 -f '.vscode/scripts/start_qgc.sh'

echo "Fatto."
