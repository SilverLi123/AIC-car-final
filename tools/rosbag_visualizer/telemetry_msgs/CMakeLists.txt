cmake_minimum_required(VERSION 3.8)
project(aic_debug_msgs)
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VisionDebug.msg"
  "msg/DigitDebug.msg"
  "msg/ControlDebug.msg"
  "msg/MuxDebug.msg"
  "msg/MapDebug.msg"
  "msg/DebugEvent.msg"
  DEPENDENCIES std_msgs sensor_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
