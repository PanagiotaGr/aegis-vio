#!/usr/bin/env bash
# Real ROS 2 CLI graph and message output.
set +e
while true; do
  clear
  printf 'ROS 2 Jazzy | AEGIS-VIO\n'
  printf '\n$ ros2 node list\n'
  timeout 3 ros2 node list --no-daemon
  printf '\n$ ros2 topic list\n'
  timeout 3 ros2 topic list --no-daemon
  printf '\n$ ros2 topic echo /aegis/risk --once\n'
  timeout 2 ros2 topic echo /aegis/risk --once
  printf '\n$ ros2 topic echo /cmd_vel --once\n'
  timeout 2 ros2 topic echo /cmd_vel --once
  sleep 1
done
