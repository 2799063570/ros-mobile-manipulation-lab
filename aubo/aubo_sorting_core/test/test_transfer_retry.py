"""Run the production pre-execution retry loop with fake planning and gripper IO."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


@unittest.skipUnless(shutil.which('g++'), 'C++ compiler unavailable')
class TransferRetry(unittest.TestCase):
    def test_loaded_motion(self):
        src = (Path(__file__).parents[1] / 'src/motion_executor.cpp').read_text()
        loop = src[src.index('  int replans=0;'):src.index('  if (compare && replans==0)')]
        mock = r"""
#include <atomic>
#include <cassert>
#include <memory>
#include <sstream>
#include <string>
#include <vector>
#define ROS_WARN_STREAM(x) do {} while(false)
#define ROS_INFO_STREAM(x) do {} while(false)
namespace ros { bool ok(){return true;} }
namespace moveit { namespace planning_interface {
struct MoveItErrorCode { enum {SUCCESS=1}; };
struct MoveGroupInterface {
  struct Plan { struct { struct { std::vector<int> points; } joint_trajectory; } trajectory_; };
};
}}
using Plan=moveit::planning_interface::MoveGroupInterface::Plan;
namespace transfer {
template<class T> bool wristWithinLimit(const T&,double){return true;} }
struct Task {
  bool payload_pending_=true, revalidate_trajectories_=false, use_payload_collision_=true;
  bool inspire_load_pending_=true, ompl=true, prefer_alternative=false;
  std::atomic<bool> grasp_secured_{true},stop_requested_{false},feedback_fault_{false};
  std::string gripper_backend_="inspire", planning_service_, planner="original";
  int transfer_audit_retries_=2,pregrasp_audit_retries_=0,inspire_initial_opening_=780;
  int failed_audits=1, plans=0, checks=0, fail_check=0, executions=0, audits=0;
  bool fatal=false, cancel=false, seeded=false;
  Task* arm_=this;
  void clearPoseTargets() {}
  void setStartStateToCurrentState() {}
  std::string getPlannerId(){return planner;}
  void setPlannerId(std::string id){planner=id;}
  bool setSeededIkTarget(int,int,double){seeded=true;return true;}
  bool setPoseTarget(int,int){seeded=false;return true;}
  bool verifyInspireGrip(const char*){return ++checks!=fail_check;}
  bool validateReservedTarget(){assert(false);return false;}
  template<class... T> void experimentEvent(T...){}
  template<class F> bool runExperimentStage(std::string,std::string,F f){return f();}
  void setFailure(std::string,std::string){}
  int plan(Plan& result){
    assert(planner=="RRTConnectPayload" && seeded==(plans==0));
    result.trajectory_.joint_trajectory.points={++plans};
    if(cancel) stop_requested_=true;
    return 1;
  }
  template<class Request> bool revalidatePlan(Plan& path,Request&,Plan*,std::string* rejected){
    assert(planner=="original");
    assert(path.trajectory_.joint_trajectory.points.front()==plans);
    if(++audits>failed_audits)return true;
    if(!fatal && rejected)*rejected="collision [camera_stand / sorting_carried_object]";
    return false;
  }
  bool run(){
    std::string description="can pre-place";
    int wrist1_limit=0,end_effector_link_=0;
    const int* transfer_goal=&end_effector_link_;
    struct Goal {std::vector<int> position_constraints{1},orientation_constraints{1};};
    struct Request {std::vector<Goal> goal_constraints{Goal()};int path_constraints=0;} request;
    Plan plan,alternative;
    plan.trajectory_.joint_trajectory.points={0};
"""
        cases = r"""
    if(stop_requested_.load() || feedback_fault_.load()) return false;
    ++executions;
    return true;
  }
};
int main(){
  for(int i=0;i<=3;i++){
    Task t;t.failed_audits=i;
    assert(t.run()==(i<=2));
    assert(t.plans==std::min(i,2) && t.audits==t.plans+1);
    assert(t.executions==(i<=2?1:0) && t.planner=="original");
  }
  Task off;off.transfer_audit_retries_=0;assert(!off.run() && !off.plans);
  Task fatal;fatal.fatal=true;assert(!fatal.run() && !fatal.plans);
  Task slip;slip.fail_check=1;assert(!slip.run() && !slip.plans);
  Task late;late.fail_check=2;assert(!late.run() && late.plans==1 && !late.executions);
  Task stop;stop.cancel=true;assert(!stop.run() && !stop.executions);
  Task fault;fault.feedback_fault_=true;assert(!fault.run() && !fault.plans);
  Task unconfirmed;unconfirmed.grasp_secured_=false;assert(!unconfirmed.run() && !unconfirmed.plans);
  Task other;other.ompl=false;assert(!other.run() && !other.plans);
}
"""
        with tempfile.TemporaryDirectory() as directory:
            source = Path(directory) / 'check.cpp'
            source.write_text(mock + loop + cases)
            binary = source.with_suffix('')
            subprocess.run(['g++', '-std=c++14', str(source), '-o', str(binary)], check=True, timeout=30)
            subprocess.run([str(binary)], check=True, timeout=5)
