#pragma once

#include <urdf_model/model.h>
#include <algorithm>
#include <cmath>
#include <string>

namespace aubo_sorting_core {
// Necessary condition for the vertical AUBO grasp. Passing this test does
// not replace joint limits, collision checking, planning or trajectory audit.
struct VerticalReach {
  double shoulder_z = 0, lateral = 0, arm = 0, wrist = 0, tool = 0;
  double margin = 0;

  bool enabled() const { return arm > 0; }

  // Reject only known geometry. An unfamiliar tool or joint layout must
  // fall back to normal planning, never silently discard the target.
  static VerticalReach fromModel(const urdf::ModelInterface& model, const std::string& base,
                                const std::string& tip, double roll, double pitch,
                                double position_tolerance, double angle_tolerance) {
    VerticalReach result;
    if (std::cos(roll)*std::cos(pitch) > -1.0+1e-10) return result;
    const char* names[] = {"shoulder_joint","upperArm_joint","foreArm_joint","wrist1_joint",
                           "wrist2_joint","wrist3_joint","ee_link_joint","gripper_joint","tcp_joint"};
    const double half_pi = std::acos(-1.0)/2;
    const double rpy[][3] = {{0,0,2*half_pi},{-half_pi,-half_pi,0},{-2*half_pi,0,0},
                             {2*half_pi,0,half_pi},{-half_pi,0,0},{half_pi,0,0},
                             {0,0,0},{0,0,0},{0,0,0}};
    const int axes[] = {2,1,0,0,1,1,2,2,2};
    double d[9];
    std::string parent = base;
    for (int i=0; i<9; ++i) {
      const auto joint = model.getJoint(names[i]);
      if (!joint || joint->parent_link_name != parent ||
          joint->type != (i<6 ? urdf::Joint::REVOLUTE : urdf::Joint::FIXED)) return result;
      if (i<6 && (std::abs(joint->axis.x)+std::abs(joint->axis.y)+std::abs(joint->axis.z-1)>1e-7))
        return result;
      parent = joint->child_link_name;
      const auto& origin = joint->parent_to_joint_origin_transform;
      const auto& q = origin.rotation;
      urdf::Rotation expected;
      expected.setFromRPY(rpy[i][0],rpy[i][1],rpy[i][2]);
      if (std::abs(q.x*expected.x+q.y*expected.y+q.z*expected.z+q.w*expected.w)<1-1e-10)
        return result;
      const double xyz[] = {origin.position.x,origin.position.y,origin.position.z};
      for (int j=0; j<3; ++j)
        if (j!=axes[i] && std::abs(xyz[j])>1e-7) return result;
      d[i]=xyz[axes[i]];
    }
    if (parent != tip) return result;
    result.shoulder_z = d[0];
    result.lateral = std::abs(d[1]);
    result.arm = std::abs(d[2])+std::abs(d[3]);
    result.wrist = std::abs(d[4]);
    result.tool = -d[5]+d[6]+d[7]+d[8];
    // Include URDF rounding, position tolerance and a possible small tool tilt.
    result.margin = .003 + std::abs(position_tolerance) +
        3*std::abs(angle_tolerance)*(std::abs(result.tool)+result.wrist);
    return result;
  }

  bool outside(double x, double y, double z) const {
    if (!enabled()) return false;
    // The upper arm and forearm move in a vertical plane at 'lateral'
    // from the base axis. With a downward TCP, wrist2's offset is horizontal.
    const double radial = std::sqrt(std::max(0.0,x*x+y*y-lateral*lateral));
    return std::hypot(std::max(0.0,radial-wrist),z+tool-shoulder_z) > arm+margin;
  }
};
}  // namespace aubo_sorting_core
