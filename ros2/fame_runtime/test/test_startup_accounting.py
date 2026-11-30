"""Run with python3 -m unittest discover -s ros2/fame_runtime/test."""

import os
from pathlib import Path
import shlex
import subprocess
import tempfile
import unittest


FSM = (
    Path(__file__).resolve().parents[3]
    / "swarm_exploration/exploration_manager/src/fame_exploration_fsm.cpp"
)

# Compile the real callback bodies against minimal state and publisher stubs.
# This keeps the event sequences runnable without ROS or a flight simulator.
STUBS = r"""
#include <cassert>
#include <iostream>
#include <memory>

#define ROS_INFO_STREAM(value) do { std::cout << value << '\n'; } while (0)

enum State { WAIT_TRIGGER, PLAN_TRAJ, PUB_TRAJ, EXEC_TRAJ };
namespace std_msgs { namespace msg { struct Empty {}; } }
struct LocalTrajData {};
struct Counter { int plan_num_ = 0; };
struct PlannerConfig { int init_plan_num_ = 2; };
struct Manager {
    Counter counter;
    PlannerConfig config;
    Counter* ed_ = &counter;
    PlannerConfig* ep_ = &config;
};
struct Planner { LocalTrajData local_data_; };
struct Frame { bool static_state_ = true; std_msgs::msg::Empty newest_traj_; };
struct Publisher {
    int count = 0;
    template<class T> void publish(const T&) { ++count; }
};
struct Execution {
    using ConstSharedPtr = std::shared_ptr<const Execution>;
    enum Status { ACCEPTED = 1, REJECTED, STOPPED, OPERATOR_STOPPED, ACTIVE };
    long traj_id;
    Status status;
};
struct FameExplorationFSM {
    State state_ = WAIT_TRIGGER;
    long pending_revision_ = -1;
    bool waiting_for_hold_ = false;
    std::shared_ptr<LocalTrajData> active_path_;
    Manager manager;
    Planner planner;
    Frame frame;
    Manager* expl_manager_ = &manager;
    Planner* planner_manager_ = &planner;
    Frame* fd_ = &frame;
    Publisher execution_stop_, swarm_traj_pub_;

    void executionCallback(const Execution::ConstSharedPtr& msg);
    void requestHold();
    void transitState(State state, const char*) { state_ = state; }
    void publish(long revision) { state_ = PUB_TRAJ; pending_revision_ = revision; }
    void report(long revision, Execution::Status status) {
        executionCallback(std::make_shared<Execution>(Execution{revision, status}));
    }
    int count() const { return manager.counter.plan_num_; }
};
"""

EVENTS = r"""
int main() {
    FameExplorationFSM ready;
    ready.publish(1);
    ready.report(1, Execution::ACCEPTED);
    assert(ready.count() == 0);
    ready.report(1, Execution::ACTIVE);
    ready.publish(2);
    ready.report(2, Execution::ACTIVE);
    assert(ready.count() == 2 && ready.swarm_traj_pub_.count == 2);

    FameExplorationFSM retry;
    retry.publish(4);
    retry.report(99, Execution::ACTIVE);
    retry.report(4, Execution::REJECTED);
    retry.report(4, Execution::ACTIVE);
    assert(retry.count() == 0 && retry.execution_stop_.count == 1);
    retry.report(0, Execution::STOPPED);
    assert(retry.state_ == PLAN_TRAJ && retry.count() == 0);

    retry.publish(10);
    retry.report(10, Execution::ACCEPTED);
    assert(retry.count() == 0);
    retry.report(10, Execution::ACTIVE);
    retry.report(10, Execution::ACTIVE);
    assert(retry.count() == 1 && retry.swarm_traj_pub_.count == 1);

    retry.publish(11);
    retry.report(11, Execution::OPERATOR_STOPPED);
    retry.report(11, Execution::ACTIVE);
    assert(retry.count() == 1 && retry.state_ == WAIT_TRIGGER);
    retry.publish(12);
    retry.report(12, Execution::ACTIVE);
    retry.publish(13);
    retry.report(13, Execution::ACTIVE);
    assert(retry.count() == 2);

    FameExplorationFSM disabled;
    disabled.manager.config.init_plan_num_ = 0;
    disabled.publish(1);
    disabled.report(1, Execution::ACTIVE);
    assert(disabled.count() == 0);
}
"""


class StartupAccountingTest(unittest.TestCase):
    def test_only_active_routes_consume_the_startup_budget(self):
        source = FSM.read_text(encoding="utf-8")
        start = source.index("void FameExplorationFSM::executionCallback")
        end = source.index("void FameExplorationFSM::sendStopMsg", start)
        compiler = shlex.split(os.environ.get("CXX", "c++"))
        with tempfile.TemporaryDirectory() as temp:
            cpp = Path(temp) / "startup_accounting.cpp"
            binary = Path(temp) / "startup_accounting"
            cpp.write_text(STUBS + source[start:end] + EVENTS, encoding="utf-8")
            subprocess.run(
                [*compiler, "-std=c++17", "-Wall", "-Wextra", "-Werror", str(cpp), "-o", str(binary)],
                check=True,
            )
            subprocess.run([str(binary)], check=True)
