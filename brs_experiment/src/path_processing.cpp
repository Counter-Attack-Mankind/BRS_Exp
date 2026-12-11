#include "brs_experiment/path_processing.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace brs_experiment {
namespace {
struct Piece { double s0, s1, k0, k1; int direction; };
struct Segment { double s0, s1; int direction; };

double AngleInterpolate(double a, double b, double ratio) {
  const double d = std::atan2(std::sin(b - a), std::cos(b - a));
  return a + ratio * d;
}

GeometricPoint Evaluate(const nlohmann::json& samples,
                        const nlohmann::json& events, double s) {
  for (const auto& e : events) {
    if (std::abs(e.at("s").get<double>() - s) < 1e-10) {
      return {s, e.at("x"), e.at("y"), e.at("yaw"),
              e.value("kappa_after", e.value("kappa_before", 0.0)), 1};
    }
  }
  auto upper = std::lower_bound(samples.begin(), samples.end(), s,
      [](const nlohmann::json& a, double value) {
        return a.at("s").get<double>() < value;
      });
  if (upper == samples.begin()) {
    const auto& a = *upper;
    return {s, a.at("x"), a.at("y"), a.at("yaw"), a.at("kappa"), 1};
  }
  if (upper == samples.end()) {
    const auto& a = samples.back();
    return {s, a.at("x"), a.at("y"), a.at("yaw"), a.at("kappa"), 1};
  }
  const auto& b = *upper; const auto& a = *(upper - 1);
  const double sa = a.at("s"), sb = b.at("s");
  const double r = sb > sa ? (s - sa) / (sb - sa) : 0.0;
  return {s, a.at("x").get<double>() + r * (b.at("x").get<double>() - a.at("x").get<double>()),
          a.at("y").get<double>() + r * (b.at("y").get<double>() - a.at("y").get<double>()),
          AngleInterpolate(a.at("yaw"), b.at("yaw"), r),
          a.at("kappa").get<double>() + r * (b.at("kappa").get<double>() - a.at("kappa").get<double>()), 1};
}
}  // namespace

bool ProcessPlannerPath(const nlohmann::json& response, double motion_epsilon,
                        double short_segment_threshold, ProcessedPath* output,
                        std::string* error) {
  if (!output) { if (error) *error = "null processed path output"; return false; }
  try {
    if (!response.value("success", false))
      throw std::runtime_error("planner response is unsuccessful");
    const auto& samples = response.at("samples");
    const auto& events = response.at("events");
    const auto& raw_pieces = response.at("pieces");
    if (!samples.is_array() || samples.size() < 2 || !raw_pieces.is_array())
      throw std::runtime_error("planner returned an incomplete geometric path");
    if (!(motion_epsilon >= 0.0) || !(short_segment_threshold >= motion_epsilon))
      throw std::runtime_error("invalid pseudo-reversal thresholds");

    ProcessedPath result;
    std::vector<Piece> pieces;
    double accumulated = 0.0;
    int previous_raw_direction = 0;
    int previous_nonzero_direction = 0;
    constexpr double kNumericalZeroLength = 1e-12;
    for (const auto& raw : raw_pieces) {
      const double length = raw.at("length");
      const int direction = raw.at("direction");
      if (direction != 1 && direction != -1)
        throw std::runtime_error("piece direction is not +1 or -1");
      if (length < -1e-12) throw std::runtime_error("piece has negative length");
      if (previous_raw_direction != 0 && direction != previous_raw_direction)
        ++result.original_gear_changes;
      previous_raw_direction = direction;
      // motion_epsilon is deliberately not used here. A positive primitive,
      // especially a reverse primitive, is real geometry and must remain in
      // both arc length and direction segmentation. Only machine-zero pieces
      // may be removed as numerical planner artefacts.
      if (length <= kNumericalZeroLength) {
        PathEvent e;
        e.s = accumulated; e.before = previous_nonzero_direction; e.after = direction;
        e.type = "pseudo_zero_length_piece"; e.retained = false;
        e.note = "Ignored for motion segmentation; geometry was not shortened";
        const auto p = Evaluate(samples, events, accumulated);
        e.x = p.x; e.y = p.y; e.yaw = p.yaw;
        e.kappa_before = raw.value("kappa_start", 0.0);
        e.kappa_after = raw.value("kappa_end", 0.0);
        result.events.push_back(e);
        continue;
      }
      pieces.push_back({accumulated, accumulated + length,
                        raw.at("kappa_start"), raw.at("kappa_end"), direction});
      if (direction > 0) result.forward_length += length;
      else result.reverse_length += length;
      accumulated += length;
      previous_nonzero_direction = direction;
    }
    if (pieces.empty()) throw std::runtime_error("path contains no nonzero motion piece");
    result.length = accumulated;

    std::vector<Segment> segments;
    for (const auto& p : pieces) {
      if (!segments.empty() && segments.back().direction == p.direction &&
          std::abs(segments.back().s1 - p.s0) <= 1e-10) {
        segments.back().s1 = p.s1;
      } else {
        segments.push_back({p.s0, p.s1, p.direction});
      }
    }
    result.gear_changes = static_cast<int>(segments.size()) - 1;
    for (const auto& segment : segments)
      result.motion_segments.push_back(
          {segment.s0, segment.s1, segment.direction});

    auto direction_at = [&](double s) {
      if (s >= pieces.back().s1 - 1e-12) return pieces.back().direction;
      for (const auto& p : pieces) if (s < p.s1 - 1e-12) return p.direction;
      return pieces.back().direction;
    };

    std::vector<double> stations;
    stations.reserve(samples.size() + events.size() + segments.size());
    for (const auto& a : samples) stations.push_back(a.at("s"));
    for (const auto& a : events) stations.push_back(a.at("s"));
    for (const auto& a : segments) { stations.push_back(a.s0); stations.push_back(a.s1); }
    std::sort(stations.begin(), stations.end());
    stations.erase(std::unique(stations.begin(), stations.end(),
        [](double a, double b) { return std::abs(a - b) < 1e-10; }), stations.end());
    for (double s : stations) {
      if (s < -1e-10 || s > result.length + 1e-8) continue;
      auto p = Evaluate(samples, events, std::max(0.0, std::min(s, result.length)));
      p.direction = direction_at(p.s + (p.s < result.length ? 1e-11 : 0.0));
      result.points.push_back(p);
    }
    if (result.points.size() < 2) throw std::runtime_error("processed path has fewer than two points");

    for (const auto& raw : events) {
      PathEvent e;
      e.s = raw.at("s"); e.x = raw.at("x"); e.y = raw.at("y"); e.yaw = raw.at("yaw");
      e.before = raw.value("gear_before", 0); e.after = raw.value("gear_after", 0);
      e.kappa_before = raw.value("kappa_before", 0.0);
      e.kappa_after = raw.value("kappa_after", 0.0);
      e.type = raw.value("type", std::string("unknown"));
      if (e.type.find("curvature_jump") != std::string::npos) ++result.curvature_jumps;
      if (e.before != e.after && e.before != 0 && e.after != 0) {
        bool real_change = false;
        for (std::size_t i = 1; i < segments.size(); ++i)
          if (std::abs(segments[i].s0 - e.s) <= motion_epsilon &&
              segments[i - 1].direction != segments[i].direction) real_change = true;
        if (!real_change) {
          e.retained = false;
          e.note = "Planner event is caused only by zero-length pieces";
          e.type = "pseudo_gear_change";
        }
      }
      result.events.push_back(e);
    }
    for (std::size_t i = 0; i < segments.size(); ++i) {
      const double length = segments[i].s1 - segments[i].s0;
      if (length + 1e-12 >= short_segment_threshold) continue;
      ++result.short_segments;
      const double s = 0.5 * (segments[i].s0 + segments[i].s1);
      const auto p = Evaluate(samples, events, s);
      PathEvent e;
      e.s = s; e.x = p.x; e.y = p.y; e.yaw = p.yaw;
      e.before = segments[i].direction; e.after = segments[i].direction;
      e.type = "short_direction_segment"; e.retained = true;
      e.note = "Nonzero segment retained to preserve continuity and collision safety; length=" +
               std::to_string(length);
      result.events.push_back(e);
    }
    std::stable_sort(result.events.begin(), result.events.end(),
                     [](const PathEvent& a, const PathEvent& b) { return a.s < b.s; });
    *output = std::move(result);
    return true;
  } catch (const std::exception& e) {
    if (error) *error = e.what();
    return false;
  }
}
}  // namespace brs_experiment
