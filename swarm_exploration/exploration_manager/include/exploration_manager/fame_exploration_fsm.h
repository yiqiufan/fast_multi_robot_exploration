#ifndef _FAME_EXPLORATION_MANAGER_H_
#define _FAME_EXPLORATION_MANAGER_H_

#include <Eigen/Eigen>

#include <fame_runtime/node.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/empty.hpp>
#include <std_msgs/msg/int32.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <visualization_msgs/msg/marker.hpp>
#include <fame_interfaces/msg/drone_state.hpp>
#include <fame_interfaces/msg/trajectory_execution.hpp>
#include <fame_interfaces/msg/pair_opt.hpp>
#include <fame_interfaces/msg/pair_opt_response.hpp>
#include <exploration_manager/collaboration_assigner.h>
#include <bspline/msg/bspline.hpp>

#include <algorithm>
#include <iostream>
#include <vector>
#include <memory>
#include <string>
#include <thread>

using Eigen::Vector3d;
using std::shared_ptr;
using std::string;
using std::unique_ptr;
using std::vector;

namespace fast_planner {
class FastPlannerManager;
class FameExplorationManager;
class PlanningVisualization;
struct FSMParam;
struct FSMData;
struct LocalTrajData;

enum EXPL_STATE { INIT, WAIT_TRIGGER, PLAN_TRAJ, PUB_TRAJ, EXEC_TRAJ, FINISH, IDLE };

inline Eigen::Vector3d geometryMsgToEigen(const geometry_msgs::msg::Point& point_msg) {
  return Eigen::Vector3d(point_msg.x, point_msg.y, point_msg.z);
}

inline geometry_msgs::msg::Point eigenToGeometryMsg(const Eigen::Vector3d& point) {
  geometry_msgs::msg::Point point_msg;
  point_msg.x = point.x();
  point_msg.y = point.y();
  point_msg.z = point.z();
  return point_msg;
}

class FameExplorationFSM {

public:
  FameExplorationFSM(/* args */) {
  }
  ~FameExplorationFSM() {
  }

  void init(fame_runtime::NodeContext& nh);

  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

private:
  /* helper functions */
  int callExplorationPlanner(const fame_runtime::Time& splice);
  void requestHold();
  void transitState(EXPL_STATE new_state, string pos_call);
  void visualize(int content);
  void clearVisMarker();
  void sendStopMsg(int code);
  void sendEmergencyMsg(bool emergency);
  int getId();
  void findUnallocated(const vector<int>& actives, vector<int>& missed);

  /* ROS functions */
  using Execution = fame_interfaces::msg::TrajectoryExecution;
  fame_runtime::Subscriber execution_sub_;
  fame_runtime::Publisher execution_stop_;
  fame_runtime::Publisher state_pub_;
  std::shared_ptr<LocalTrajData> active_path_;
  bool has_executed_trajectory_ = false;
  int64_t pending_revision_ = -1;
  bool waiting_for_hold_ = false;
  void executionCallback(const Execution::ConstSharedPtr& msg);
  void FSMCallback(const fame_runtime::TimerEvent& e);
  void safetyCallback(const fame_runtime::TimerEvent& e);
  void frontierCallback(const fame_runtime::TimerEvent& e);
  void heartbitCallback(const fame_runtime::TimerEvent& e);
  void triggerCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr& msg);
  void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr& msg);

  // Swarm
  void droneStateTimerCallback(const fame_runtime::TimerEvent& e);
  void droneStateMsgCallback(const fame_interfaces::msg::DroneState::ConstSharedPtr& msg);
  void optTimerCallback(const fame_runtime::TimerEvent& e);
  void optMsgCallback(const fame_interfaces::msg::PairOpt::ConstSharedPtr& msg);
  void optResMsgCallback(const fame_interfaces::msg::PairOptResponse::ConstSharedPtr& msg);
  void swarmTrajCallback(const bspline::msg::Bspline::ConstSharedPtr& msg);
  void swarmTrajTimerCallback(const fame_runtime::TimerEvent& e);

  /* planning utils */
  shared_ptr<FastPlannerManager> planner_manager_;
  shared_ptr<FameExplorationManager> expl_manager_;
  shared_ptr<PlanningVisualization> visualization_;
  shared_ptr<CollaborationAssigner> coll_assigner_;

  shared_ptr<FSMParam> fp_;
  shared_ptr<FSMData> fd_;
  EXPL_STATE state_;

  /* ROS utils */
  fame_runtime::NodeContext node_;
  fame_runtime::Timer exec_timer_, safety_timer_, vis_timer_, frontier_timer_;
  fame_runtime::Subscriber trigger_sub_, odom_sub_;
  fame_runtime::Publisher replan_pub_, new_pub_, bspline_pub_;

  // Logging
  fame_runtime::Timer heartbit_timer_;
  fame_runtime::Publisher stop_pub_, heartbit_pub_;

  // Emergency handler
  fame_runtime::Publisher emergency_handler_pub_;
  size_t num_fail_;

  // Swarm state
  fame_runtime::Publisher drone_state_pub_, opt_pub_, opt_res_pub_, swarm_traj_pub_, grid_tour_pub_,
      hgrid_pub_;
  fame_runtime::Subscriber drone_state_sub_, opt_sub_, opt_res_sub_, swarm_traj_sub_;
  fame_runtime::Timer drone_state_timer_, opt_timer_, swarm_traj_timer_;
};

}  // namespace fast_planner

#endif
