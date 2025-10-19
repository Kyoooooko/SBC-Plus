cmake_minimum_required(VERSION 3.5)
project(sbc_plus_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
set(msg_files
  "msg/Keyframe.msg"
  "msg/RetrievalCandidate.msg"
  "msg/LoopConstraint.msg"
  "msg/BevGrid.msg"
)
rosidl_generate_interfaces(${PROJECT_NAME}
  ${msg_files}
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs nav_msgs
  SKIP_INSTALL
)
ament_export_dependencies(rosidl_default_runtime)
ament_package()