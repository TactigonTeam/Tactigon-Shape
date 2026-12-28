cmake_minimum_required(VERSION 3.8)
project(braccio_ros_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/BraccioCommand.msg"
  "msg/BraccioMove.msg"
  "msg/BraccioWrist.msg"
  "msg/BraccioGripper.msg"
  "msg/BraccioHome.msg"
  "msg/BraccioOn.msg"
  "msg/BraccioOff.msg"
  "msg/BraccioResponse.msg"
  DEPENDENCIES builtin_interfaces
  DEPENDENCIES std_msgs
)

ament_package()
