# Message-only stand-in for Livox-SDK/livox_ros_driver (only CustomMsg/CustomPoint are
# needed to compile R3LIVE / FAST-LIO and to replay the R3LIVE dataset; no hardware driver).
cmake_minimum_required(VERSION 3.0.2)
project(livox_ros_driver)
find_package(catkin REQUIRED COMPONENTS message_generation std_msgs)
add_message_files(FILES CustomPoint.msg CustomMsg.msg)
generate_messages(DEPENDENCIES std_msgs)
catkin_package(CATKIN_DEPENDS message_runtime std_msgs)
