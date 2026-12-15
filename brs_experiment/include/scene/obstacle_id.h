#pragma once

#include <limits>
#include <regex>
#include <set>
#include <stdexcept>
#include <string>

namespace scene {
// Preserve the exact label in scene files. Compare numeric suffixes across
// NOKOV aliases, StaticN and legacy obstacle_N scenes, including ID zero.
inline int ObstacleId(const std::string& name) {
  static const std::regex pattern("(?:(?:obs(?:tacle)?|static)_?)?([0-9]+)",
                                  std::regex::icase);
  std::smatch match;
  if (!std::regex_match(name, match, pattern)) return -1;
  try {
    const int id = std::stoi(match[1]);
    return id == std::numeric_limits<int>::max() ? -1 : id;  // RViz deletion uses inclusive int ranges.
  } catch (const std::out_of_range&) {
    return -1;
  }
}

inline std::string ObstacleKey(const std::string& name) {
  const int id = ObstacleId(name);
  return id < 0 ? name : std::to_string(id);
}

template <class Obstacles>
void CheckObstacleIds(const Obstacles& obstacles) {
  std::set<std::string> ids;
  for (const auto& o : obstacles) {
    if (o.id.empty() || !ids.insert(ObstacleKey(o.id)).second)
      throw std::runtime_error("Empty or duplicate obstacle ID: " + o.id);
  }
}
}  // namespace scene
