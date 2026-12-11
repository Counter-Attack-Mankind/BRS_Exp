#pragma once

#include <cstddef>
#include <string>
#include <utility>

#include "optimizer/trajectory.h"

namespace visualization {

class FootprintVisualizer {
 public:
  explicit FootprintVisualizer(std::string namespace_prefix = "trajectory",
                               std::string planner = "BRS")
      : namespace_prefix_(std::move(namespace_prefix)),
        planner_(std::move(planner)) {}
  void Update(const optimizer::FootprintInterval& interval,
              std::size_t interval_index, bool force = false);
  void Clear();

 private:
  std::size_t last_interval_ = static_cast<std::size_t>(-1);
  std::string namespace_prefix_;
  std::string planner_;
};

}  // namespace visualization
