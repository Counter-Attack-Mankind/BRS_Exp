#include "brs_experiment/time_parameterization.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace brs_experiment {
namespace {
GeometricPoint Midpoint(const GeometricPoint& a, const GeometricPoint& b, int direction) {
  const double d = std::atan2(std::sin(b.yaw - a.yaw), std::cos(b.yaw - a.yaw));
  return {0.5 * (a.s + b.s), 0.5 * (a.x + b.x), 0.5 * (a.y + b.y),
          a.yaw + 0.5 * d, 0.5 * (a.kappa + b.kappa), direction};
}

GeometricPoint AtStation(const std::vector<GeometricPoint>& points, double s,
                         int direction) {
  auto upper = std::lower_bound(
      points.begin(), points.end(), s,
      [](const GeometricPoint& point, double station) {
        return point.s < station;
      });
  if (upper == points.begin()) {
    GeometricPoint result = *upper; result.s = s; result.direction = direction;
    return result;
  }
  if (upper == points.end()) {
    GeometricPoint result = points.back(); result.s = s; result.direction = direction;
    return result;
  }
  if (std::abs(upper->s - s) <= 1e-12) {
    GeometricPoint result = *upper; result.direction = direction; return result;
  }
  const auto& a = *(upper - 1); const auto& b = *upper;
  const double ratio = (s - a.s) / (b.s - a.s);
  const double yaw_delta = std::atan2(std::sin(b.yaw - a.yaw),
                                      std::cos(b.yaw - a.yaw));
  return {s, a.x + ratio * (b.x - a.x), a.y + ratio * (b.y - a.y),
          a.yaw + ratio * yaw_delta,
          a.kappa + ratio * (b.kappa - a.kappa), direction};
}
}  // namespace

bool ParameterizeByArcLength(const ProcessedPath& path,
                             const TimingParameters& p,
                             std::vector<ReferenceTrajectoryPoint>* trajectory,
                             std::string* error) {
  if (!trajectory) { if (error) *error = "null trajectory output"; return false; }
  try {
    if (path.points.size() < 2) throw std::runtime_error("geometric path is empty");
    if (p.max_forward_speed <= 0.0 || p.max_reverse_speed <= 0.0 ||
        p.max_acceleration <= 0.0 || p.max_deceleration <= 0.0)
      throw std::runtime_error("speed and acceleration limits must be positive");
    if (path.motion_segments.empty())
      throw std::runtime_error("path has no motion segments derived from pieces");

    std::vector<ReferenceTrajectoryPoint> result;
    double current_time = 0.0;
    for (const auto& segment : path.motion_segments) {
      if (segment.direction != 1 && segment.direction != -1)
        throw std::runtime_error("invalid motion-segment direction");
      if (!(segment.s_end > segment.s_begin))
        throw std::runtime_error("non-positive motion segment from pieces");
      std::vector<GeometricPoint> nodes;
      nodes.push_back(AtStation(path.points, segment.s_begin,
                                segment.direction));
      for (const auto& point : path.points) {
        if (point.s > segment.s_begin + 1e-12 &&
            point.s < segment.s_end - 1e-12) {
          GeometricPoint value = point;
          value.direction = segment.direction;
          // Only exact/reversed duplicate arc-length samples are removed.
          // Every positive ds, however small, remains inside this same scan.
          if (value.s > nodes.back().s + 1e-12) nodes.push_back(value);
        }
      }
      GeometricPoint end = AtStation(path.points, segment.s_end,
                                     segment.direction);
      if (end.s > nodes.back().s + 1e-12) nodes.push_back(end);
      else nodes.back() = end;
      if (nodes.size() < 2)
        throw std::runtime_error("motion segment collapsed after duplicate removal");
      // Two zero-speed endpoints cannot represent a triangular profile. Add
      // one geometric midpoint without deleting or joining any motion segment.
      if (nodes.size() == 2)
        nodes.insert(nodes.begin() + 1, Midpoint(nodes.front(), nodes.back(), segment.direction));

      const double limit = segment.direction > 0 ? p.max_forward_speed : p.max_reverse_speed;
      std::vector<double> speed(nodes.size(), limit);
      speed.front() = 0.0; speed.back() = 0.0;
      for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
        const double ds = nodes[i + 1].s - nodes[i].s;
        if (ds <= 0.0) throw std::runtime_error("non-increasing arc length in motion segment");
        speed[i + 1] = std::min(speed[i + 1],
            std::sqrt(std::max(0.0, speed[i] * speed[i] + 2.0 * p.max_acceleration * ds)));
      }
      for (std::size_t i = nodes.size() - 1; i > 0; --i) {
        const double ds = nodes[i].s - nodes[i - 1].s;
        speed[i - 1] = std::min(speed[i - 1],
            std::sqrt(std::max(0.0, speed[i] * speed[i] + 2.0 * p.max_deceleration * ds)));
      }

      std::vector<double> dt(nodes.size() - 1), acceleration(nodes.size(), 0.0);
      for (std::size_t i = 0; i + 1 < nodes.size(); ++i) {
        const double ds = nodes[i + 1].s - nodes[i].s;
        const double sum = speed[i] + speed[i + 1];
        if (sum <= std::numeric_limits<double>::epsilon())
          throw std::runtime_error("zero-speed interval remains after short-segment handling");
        dt[i] = 2.0 * ds / sum;
        if (!(dt[i] > 0.0) || !std::isfinite(dt[i]))
          throw std::runtime_error("invalid trajectory time interval");
        const double v0 = segment.direction * speed[i];
        const double v1 = segment.direction * speed[i + 1];
        acceleration[i] = (v1 - v0) / dt[i];
      }

      for (std::size_t i = 0; i < nodes.size(); ++i) {
        ReferenceTrajectoryPoint point;
        point.time = current_time; point.x = nodes[i].x; point.y = nodes[i].y;
        point.yaw = nodes[i].yaw; point.velocity = segment.direction * speed[i];
        point.acceleration = acceleration[i]; point.gear = segment.direction;
        if (!result.empty() && i == 0) {
          // Shared change point: keep one zero-speed point and assign it the
          // gear/acceleration of the interval that starts at that point.
          result.back().gear = point.gear;
          result.back().velocity = 0.0;
          result.back().acceleration = point.acceleration;
        } else {
          result.push_back(point);
        }
        if (i + 1 < nodes.size()) current_time += dt[i];
      }
    }
    if (result.size() < 2) throw std::runtime_error("trajectory contains fewer than two points");
    result.front().velocity = 0.0;
    result.back().velocity = 0.0; result.back().acceleration = 0.0;
    if (result.size() > 1) result.back().gear = result[result.size() - 2].gear;
    for (std::size_t i = 1; i < result.size(); ++i)
      if (!(result[i].time > result[i - 1].time))
        throw std::runtime_error("trajectory time is not strictly increasing");
    *trajectory = std::move(result);
    return true;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}
}  // namespace brs_experiment
