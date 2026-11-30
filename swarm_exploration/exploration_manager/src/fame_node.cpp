#include <fame_runtime/node.hpp>
#include <exploration_manager/fame_exploration_fsm.h>

#include <plan_manage/backward.hpp>
namespace backward {
backward::SignalHandling sh;
}

using namespace fast_planner;

int main(int argc, char** argv) {
  fame_runtime::init(argc, argv, "fame_node");
  fame_runtime::NodeContext nh("~");

  FameExplorationFSM expl_fame;
  expl_fame.init(nh);

  std::this_thread::sleep_for(std::chrono::duration<double>(1.0));
  fame_runtime::spin();

  return 0;
}
