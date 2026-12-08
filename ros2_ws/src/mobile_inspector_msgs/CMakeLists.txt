cmake_minimum_required(VERSION 3.8)
project(mobile_inspector_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/ImuRead.srv"
  "srv/TofRead.srv"
  "srv/GeigerMeasure.srv"
  "srv/GripperAngle.srv"
  "srv/GripperTightness.srv"
  "srv/GripperRelease.srv"
  DEPENDENCIES builtin_interfaces std_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
