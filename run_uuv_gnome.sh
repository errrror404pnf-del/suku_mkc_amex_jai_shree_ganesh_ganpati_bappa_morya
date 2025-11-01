#!/bin/bash

> /tmp/uuv_terminals.pids

WRAPPER="/home/auviitk/Desktop/test/uuv_terminal_wrapper.sh"

declare -a commands=(
  "'ros2 launch uuv_gazebo_worlds lake.launch'"
  "'ros2 launch uuv_descriptions upload_rexrov_default.launch.py mode:=default x:=0 y:=0 z:=0 namespace:=rexrov'"
  "'python3 src/imu_filter.py'"
  "'python3 src/dvl_filter.py'"
  "'python3 src/odom.py'"
  "'ros2 launch uuv_control_cascaded_pid key_board_velocity.launch uuv_name:=rexrov model_name:=rexrov'"
  "'bash'"
  "'bash'"
)

declare -a titles=(
  "lake.launch"
  "upload_rexrov"
  "imu_filter.py"
  "dvl_filter.py"
  "odom.py"
  "keyboard_velocity"
)

for i in "${!commands[@]}"; do
  gnome-terminal --window --title="${titles[$i]}" -- bash -c "$WRAPPER ${commands[$i]}"
done

