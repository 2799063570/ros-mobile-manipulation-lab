#pragma once

#include <aubo_moveit_config/spline_dynamics.h>
#include <trajectory_msgs/JointTrajectory.h>
#include <utility>

namespace aubo_sorting_core {
// IPTP bounds waypoint derivatives. The controller executes the quintic
// between them, whose peak acceleration can be higher. Stretch time before
// scene validation and recording; never change the joint-space curve.
inline double retimeCartesianSpline(trajectory_msgs::JointTrajectory& path,
                                    const std::vector<std::pair<double, double>>& limits) {
  namespace spline = aubo_moveit_config::spline_dynamics;
  const auto n = path.joint_names.size();
  if (!n || limits.size() != n || path.points.size() < 2 ||
      path.points.front().time_from_start < ros::Duration())
    throw std::invalid_argument("invalid Cartesian trajectory");
  double scale = 1.;
  for (std::size_t k=0; k<path.points.size(); ++k) {
    const auto& b = path.points[k];
    if (b.positions.size()!=n || b.velocities.size()!=n || b.accelerations.size()!=n)
      throw std::invalid_argument("missing Cartesian waypoint derivatives");
    if (!k) continue;
    const auto& a = path.points[k-1];
    const double dt = (b.time_from_start-a.time_from_start).toSec();
    for (std::size_t j=0; j<n; ++j) {
      const double v = limits[j].first, acc = limits[j].second;
      if (!std::isfinite(v) || !std::isfinite(acc) || v<=0 || acc<=0)
        throw std::invalid_argument("invalid dynamics limits for "+path.joint_names[j]);
      const auto peak = spline::peaks(spline::quintic(
          a.positions[j], a.velocities[j], a.accelerations[j],
          b.positions[j], b.velocities[j], b.accelerations[j], dt), dt);
      scale = std::max({scale, peak[0]/v, std::sqrt(peak[1]/acc)});
    }
  }
  if (scale > 1.) scale *= 1.001;
  // As in the OMPL adapter, leave time to bridge from the previous held
  // command to the measured start, without overwriting waypoint zero.
  const double lead = std::max(0., .2 - scale * path.points.front().time_from_start.toSec());
  for (auto& p : path.points) {
    p.time_from_start = ros::Duration(lead + scale * p.time_from_start.toSec());
    for (double& v : p.velocities) v /= scale;
    for (double& a : p.accelerations) a /= scale*scale;
  }
  return scale;
}
}  // namespace aubo_sorting_core
