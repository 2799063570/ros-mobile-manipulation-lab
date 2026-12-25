"""Exercise the production post-lift gate with source-stamped detector frames."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest


@unittest.skipUnless(shutil.which('g++'), 'C++ compiler unavailable')
class PickSiteTest(unittest.TestCase):
    def test_fresh_frames_before_transfer(self):
        src = (Path(__file__).parents[1] / 'src/pick_place.cpp').read_text()
        method = src[src.index('bool SortingTask::verifyPickSite('):
                     src.index('bool SortingTask::pickAndPlaceImpl(')]
        mock = r'''
#include <atomic>
#include <cassert>
#include <cmath>
#include <functional>
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>
namespace ros {
double seconds=10.;
bool ok(){return true;}
struct Time {
  double sec;
  static Time now(){return {seconds};}
  double toSec() const {return sec;}
  Time operator-(Time b) const {return {sec-b.sec};}
  Time operator+(Time b) const {return {sec+b.sec};}
  bool operator<(Time b) const {return sec<b.sec;}
  bool operator>(Time b) const {return sec>b.sec;}
  bool operator<=(Time b) const {return sec<=b.sec;}
};
using WallTime=Time;
Time WallDuration(double d){return {d};}
}
namespace aubo_perception {
struct DetectedObject {
  std::string category="box";
  struct {struct {double x=.1,y=.2,z=.04;} position;} pose;
  double object_height=.04;
  bool depth_valid=true;
};
struct DetectedObjectArray {
  struct {ros::Time stamp;std::string frame_id="base_link";} header;
  std::string sensor_frame="camera";
  bool observation_valid=true;
  std::vector<DetectedObject> objects;
};
using DetectedObjectArrayConstPtr=std::shared_ptr<const DetectedObjectArray>;
}
using namespace aubo_perception;
struct SortingTask {
  double inspire_vision_timeout_=.2,queue_frame_max_age_=1.,inspire_match_xy_=.025,inspire_match_z_=.01;
  std::mutex data_mutex_;
  std::atomic<bool> stop_requested_{false};
  DetectedObjectArrayConstPtr detections_;
  std::string target_frame_="base_link",result,reason;
  std::string objectCategory(const DetectedObject& d){return d.category;}
  void setFailure(std::string code,std::string detail){reason=detail;assert(code=="GRASP_UNCONFIRMED");}
  void experimentEvent(std::string,std::string,std::string,std::string status,int,int,int,
                       std::function<void(std::ostream&)> fields) {
    std::ostringstream out;fields(out);result=status;
  }
  std::string script;
  bool wallSleep(double d,const std::atomic<bool>& stop) {
    ros::seconds+=d;
    if(script.empty())return !stop.load();
    char c=script[0];script.erase(0,1);
    if(c=='!'){stop_requested_=true;return false;}
    if(c=='r')return true; // repeated callback snapshot
    auto f=std::make_shared<DetectedObjectArray>();
    f->header.stamp=ros::Time::now();
    if(c=='s')f->header.stamp.sec-=.3; // acquired before lift
    if(c=='f')f->header.stamp.sec+=1;
    if(c=='w')f->header.frame_id="camera";
    if(c=='i')f->observation_valid=false;
    if(c=='e')f->sensor_frame.clear();
    if(c=='a')f->header.stamp.sec-=.01;
    DetectedObject o;
    if(c=='h')o.pose.position.z+=.20; // held object
    if(c=='l')o.pose.position.z-=.02; // exposed lower layer
    if(c=='n')o.pose.position.x+=.04; // neighbour
    if(c=='d')o.depth_valid=false;
    if(c=='c')o.category="can";
    if(c!='-')f->objects.push_back(o);
    detections_=f;
    return true;
  }
  bool verifyPickSite(const DetectedObject&);
};
'''
        cases = r'''
int main(){
  for(auto script:{"--","-rr","sss","fff","iii","www","ddd","-i--","p-p-"}) {
    SortingTask task;task.script=script;
    assert(!task.verifyPickSite(DetectedObject()) && task.result=="inconclusive");
  }
  for(auto script:{"---","hln","ccc","p---","rr---","s---"}) {
    SortingTask task;task.script=script;
    assert(task.verifyPickSite(DetectedObject()) && task.result=="no_match");
  }
  SortingTask invalid;invalid.script="aiew";invalid.queue_frame_max_age_=.005;
  assert(!invalid.verifyPickSite(DetectedObject()));
  assert(invalid.reason.find("invalid=4")!=std::string::npos);
  assert(invalid.reason.find("stale=1 observation_invalid=1 missing_sensor_frame=1 wrong_frame=1")!=std::string::npos);
  SortingTask missed;missed.script="pp---";
  assert(!missed.verifyPickSite(DetectedObject()) && missed.result=="target_remains");
  SortingTask stopped;stopped.script="-!--";
  assert(!stopped.verifyPickSite(DetectedObject()) && stopped.result.empty());
}
'''
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory)
            (path / 'check.cpp').write_text(mock + method + cases)
            subprocess.run(['g++', '-std=c++14', str(path / 'check.cpp'), '-o',
                            str(path / 'check')], check=True, timeout=30)
            subprocess.run([str(path / 'check')], check=True, timeout=5)
