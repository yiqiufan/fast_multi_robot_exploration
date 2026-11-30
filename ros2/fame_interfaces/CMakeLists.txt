cmake_minimum_required(VERSION 3.16)
project(fame_interfaces)
find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(fame_interfaces
  "msg/TrajectoryExecution.msg"
  "msg/ChunkData.msg"
  "msg/ChunkStamps.msg"
  "msg/IdxList.msg"
  "msg/DeletedGoals.msg"
  "msg/DroneState.msg"
  "msg/GridIds.msg"
  "msg/GridTour.msg"
  "msg/HGrid.msg"
  "msg/PairOpt.msg"
  "msg/PairOptResponse.msg"
  "msg/SentGoals.msg"
  "srv/SolveMTSP.srv"
  DEPENDENCIES geometry_msgs builtin_interfaces)
ament_package()
