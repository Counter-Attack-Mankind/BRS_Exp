#include "brs_experiment/visualization_adapter.hpp"

#include <algorithm>
#include <cmath>

#include "common/math/pose.h"

namespace brs_experiment {
namespace {
double CurvatureAt(const std::vector<GeometricPoint>& points, double x,
                   double y, std::size_t hint) {
  if (points.empty()) return 0.0;
  std::size_t best = std::min(hint, points.size() - 1);
  double distance = std::hypot(points[best].x - x, points[best].y - y);
  const std::size_t first = best > 3 ? best - 3 : 0;
  const std::size_t last = std::min(points.size(), best + 5);
  for (std::size_t i = first; i < last; ++i) {
    const double candidate = std::hypot(points[i].x - x, points[i].y - y);
    if (candidate < distance) { distance = candidate; best = i; }
  }
  return points[best].kappa;
}
}  // namespace

optimizer::Trajectory ToVisualizationTrajectory(
    const std::vector<ReferenceTrajectoryPoint>& source,
    const std::vector<GeometricPoint>& geometry,
    const VehicleParameter& vehicle) {
  optimizer::Trajectory output;
  if (source.size() < 2) return output;
  output.nodes.reserve(source.size());
  output.intervals.reserve(source.size() - 1);
  std::vector<double> steering(source.size(), 0.0);
  for (std::size_t i = 0; i < source.size(); ++i) {
    optimizer::TrajectoryNode node;
    node.x = source[i].x; node.y = source[i].y; node.theta = source[i].yaw;
    node.v = source[i].velocity; node.a = source[i].acceleration;
    const double kappa = CurvatureAt(geometry, node.x, node.y, i);
    steering[i] = std::atan(vehicle.wheel_base * kappa);
    node.phy = steering[i];
    output.nodes.push_back(node);
  }
  for (std::size_t i = 0; i + 1 < source.size(); ++i) {
    optimizer::FootprintInterval interval;
    interval.dt = source[i + 1].time - source[i].time;
    interval.s = std::hypot(source[i + 1].x - source[i].x,
                            source[i + 1].y - source[i].y);
    interval.gear = source[i].gear > 0;
    interval.k = CurvatureAt(geometry, source[i].x, source[i].y, i);
    output.nodes[i].w = (steering[i + 1] - steering[i]) / interval.dt;
    const auto box = vehicle.GenerateBox(
        common::math::Pose(source[i].x, source[i].y, source[i].yaw));
    const auto corners = box.corners();
    for (std::size_t c = 0; c < interval.corners.size(); ++c)
      interval.corners[c] = corners[c];
    output.intervals.push_back(interval);
  }
  output.nodes.back().w = 0.0;
  return output;
}
}  // namespace brs_experiment
