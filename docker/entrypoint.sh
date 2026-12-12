#!/bin/bash
# Source ROS + workspace; ROS master on a configurable port (default 11311) so parallel runs do not clash.
source /opt/ros/noetic/setup.bash
source /catkin_ws/devel/setup.bash
export ROS_PORT=${ROS_PORT:-11311}
export ROS_MASTER_URI=http://localhost:${ROS_PORT}
exec "$@"
