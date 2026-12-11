#!/bin/bash
# Source ROS + workspace, point ROS at a private master port (ROS_MASTER_PORT, default 11699) and exec the command.
# (ros_environment's setup.bash defaults ROS_MASTER_URI to :11311, so it is overridden after sourcing.)
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_MASTER_PORT=${ROS_MASTER_PORT:-11699}
export ROS_IP=${ROS_IP:-127.0.0.1}
export ROS_MASTER_URI=http://127.0.0.1:${ROS_MASTER_PORT}
exec "$@"
