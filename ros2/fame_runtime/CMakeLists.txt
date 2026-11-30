cmake_minimum_required(VERSION 3.16)
project(fame_runtime)
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(bspline REQUIRED)
find_package(fame_interfaces REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem)
set(CMAKE_CXX_STANDARD 17)
set(FAME ${CMAKE_CURRENT_SOURCE_DIR}/../../swarm_exploration)
add_executable(fame_node
  ${FAME}/active_perception/src/traj_visibility.cpp
  ${FAME}/active_perception/src/heading_planner.cpp
  ${FAME}/active_perception/src/frontier_finder.cpp
  ${FAME}/active_perception/src/graph_node.cpp
  ${FAME}/active_perception/src/perception_utils.cpp
  ${FAME}/active_perception/src/uniform_grid.cpp
  ${FAME}/active_perception/src/hgrid.cpp
  ${FAME}/plan_env/src/sdf_map.cpp
  ${FAME}/plan_env/src/obj_predictor.cpp
  ${FAME}/plan_env/src/edt_environment.cpp
  ${FAME}/plan_env/src/raycast.cpp
  ${FAME}/plan_env/src/map_ros.cpp
  ${FAME}/plan_env/src/multi_map_manager.cpp
  ${FAME}/path_searching/src/kinodynamic_astar.cpp
  ${FAME}/path_searching/src/astar2.cpp
  ${FAME}/path_searching/src/topo_prm.cpp
  ${FAME}/bspline/src/non_uniform_bspline.cpp
  ${FAME}/bspline_opt/src/bspline_optimizer.cpp
  ${FAME}/poly_traj/src/polynomial_traj.cpp
  ${FAME}/plan_manage/src/planner_manager.cpp
  ${FAME}/plan_manage/src/planner_manager_dev.cpp
  ${FAME}/traj_utils/src/planning_visualization.cpp
  ${FAME}/exploration_manager/src/fame_node.cpp
  ${FAME}/exploration_manager/src/fame_exploration_fsm.cpp
  ${FAME}/exploration_manager/src/fame_exploration_manager.cpp
  ${FAME}/exploration_manager/src/role_assigner.cpp
  ${FAME}/exploration_manager/src/collaboration_assigner.cpp
)
target_include_directories(fame_node PRIVATE include ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS} ${FAME}/active_perception/include ${FAME}/plan_env/include ${FAME}/path_searching/include ${FAME}/bspline/include ${FAME}/bspline_opt/include ${FAME}/poly_traj/include ${FAME}/plan_manage/include ${FAME}/traj_utils/include ${FAME}/exploration_manager/include ${FAME}/utils/lkh_tsp_solver/include ${FAME}/utils/lkh_mtsp_solver/include)
ament_target_dependencies(fame_node rclcpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs message_filters pcl_conversions cv_bridge tf2_geometry_msgs bspline fame_interfaces)
target_link_libraries(fame_node Eigen3::Eigen Boost::filesystem ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} nlopt)
set(LKH ${FAME}/utils/lkh_mtsp_solver)
file(GLOB lkh_sources CONFIGURE_DEPENDS ${LKH}/src/*.c)
add_executable(mtsp_node ${lkh_sources} ${LKH}/src2/lkh3_interface.cpp ${LKH}/src2/mtsp_node.cpp)
target_include_directories(mtsp_node PRIVATE include ${LKH}/include ${LKH}/include/lkh_mtsp_solver)
target_compile_options(mtsp_node PRIVATE $<$<COMPILE_LANGUAGE:C>:-fcommon>)
ament_target_dependencies(mtsp_node rclcpp std_msgs fame_interfaces)
target_link_libraries(mtsp_node m)
install(TARGETS fame_node mtsp_node DESTINATION lib/${PROJECT_NAME})
ament_package()
