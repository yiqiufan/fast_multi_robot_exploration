cmake_minimum_required(VERSION 3.16)
project(bspline)
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(bspline
  "msg/Bspline.msg"
  DEPENDENCIES geometry_msgs builtin_interfaces)
ament_package()
