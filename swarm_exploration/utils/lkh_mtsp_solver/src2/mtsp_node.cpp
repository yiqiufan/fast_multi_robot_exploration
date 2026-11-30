#include <fame_runtime/node.hpp>
#include <std_msgs/msg/empty.hpp>
#include <string>

#include <lkh_mtsp_solver/lkh3_interface.h>
#include <fame_interfaces/srv/solve_mtsp.hpp>

using std::string;

std::string mtsp_dir1_;
std::string mtsp_dir2_;
std::string mtsp_dir3_;
int drone_id_, problem_id_;

bool mtspCallback(
    fame_interfaces::srv::SolveMTSP::Request& req, fame_interfaces::srv::SolveMTSP::Response& res) {

  if (req.prob == 1)
    solveMTSPWithLKH3(mtsp_dir1_.c_str());
  else if (req.prob == 2)
    solveMTSPWithLKH3(mtsp_dir2_.c_str());
  else if (req.prob == 3) {
    // solveMTSPWithLKH3(mtsp_dir3_.c_str());
    string cmd = "/usr/local/bin/LKH " + mtsp_dir3_;
    system(cmd.c_str());
  }

  // ROS_INFO("MTSP server %d solve prob", drone_id_);
  return true;
}

int main(int argc, char** argv) {
  fame_runtime::init(argc, argv, "mtsp_node");
  fame_runtime::NodeContext nh("~");

  // Read mtsp file dir
  std::string mtsp_dir;
  nh.param("exploration/mtsp_dir", mtsp_dir, std::string("null"));
  nh.param("exploration/drone_id", drone_id_, 1);
  nh.param("exploration/problem_id", problem_id_, 1);

  mtsp_dir1_ = mtsp_dir + "/amtsp_" + std::to_string(drone_id_) + ".par";
  mtsp_dir2_ = mtsp_dir + "/amtsp2_" + std::to_string(drone_id_) + ".par";
  mtsp_dir3_ = mtsp_dir + "/amtsp3_" + std::to_string(drone_id_) + ".par";

  string service_name;
  if (problem_id_ == 1) {  // TSP
    service_name = "/solve_tsp_" + std::to_string(drone_id_);
  } else if (problem_id_ == 2) {  // ACVRP
    service_name = "/solve_acvrp_" + std::to_string(drone_id_);
  }
  fame_runtime::ServiceServer mtsp_server = fame_runtime::node->create_service<fame_interfaces::srv::SolveMTSP>(service_name, [](std::shared_ptr<fame_interfaces::srv::SolveMTSP::Request> req, std::shared_ptr<fame_interfaces::srv::SolveMTSP::Response> res) { mtspCallback(*req,*res); });

  ROS_WARN("MTSP server %d is ready.", drone_id_);
  fame_runtime::spin();

  return 1;
}
