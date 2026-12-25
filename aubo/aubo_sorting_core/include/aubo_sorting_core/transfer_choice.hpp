#pragma once

#include <trajectory_msgs/JointTrajectory.h>
#include <algorithm>
#include <cmath>
#include <limits>

namespace aubo_sorting_core {
namespace transfer {

inline bool wristWithinLimit(const trajectory_msgs::JointTrajectory& path, double limit) {
  if (limit <= 0.0) return true;
  const auto it = std::find(path.joint_names.begin(), path.joint_names.end(), "wrist1_joint");
  if (it == path.joint_names.end()) return false;
  const auto index = static_cast<std::size_t>(it-path.joint_names.begin());
  for (const auto& point : path.points)
    if (index >= point.positions.size() || !std::isfinite(point.positions[index]) ||
        std::abs(point.positions[index]) > limit + 1e-3) return false;
  return true;
}

// Score the actual timed result returned by the planning pipeline. No angle
// wrapping: the bounded wrist and elbow have to travel the commanded distance.
inline double travel(const trajectory_msgs::JointTrajectory& path) {
  const double invalid=std::numeric_limits<double>::infinity();
  double sum=0.0, previous=-1.0;
  if (path.joint_names.empty() || path.points.size()<2) return invalid;
  for (std::size_t i=0; i<path.points.size(); ++i) {
    const auto& point=path.points[i];
    const double time=point.time_from_start.toSec();
    if (time<0.0 || time<=previous || point.positions.size()!=path.joint_names.size())
      return invalid;
    previous=time;
    for (std::size_t j=0; j<point.positions.size(); ++j) {
      if (!std::isfinite(point.positions[j])) return invalid;
      if (i) sum+=std::abs(point.positions[j]-path.points[i-1].positions[j]);
    }
  }
  return sum;
}

inline bool prefer(const trajectory_msgs::JointTrajectory& original,
                   const trajectory_msgs::JointTrajectory& candidate,
                   double search_s, double wrist_limit) {
  const double before=travel(original), after=travel(candidate);
  if (!std::isfinite(before) || !std::isfinite(after) || after>before+1e-6 ||
      candidate.joint_names!=original.joint_names || !wristWithinLimit(candidate,wrist_limit) ||
      !std::isfinite(search_s) || search_s<0) return false;
  const double original_s=original.points.back().time_from_start.toSec();
  return candidate.points.back().time_from_start.toSec()+search_s+0.25 < original_s;
}
}  // namespace transfer
}  // namespace aubo_sorting_core
