#pragma once
#include <string>
#include <vector>
#include "brs_experiment/types.hpp"

namespace brs_experiment {
bool ParameterizeByArcLength(const ProcessedPath& path,
                             const TimingParameters& parameters,
                             std::vector<TrajectoryPoint>* trajectory,
                             std::string* error);
}  // namespace brs_experiment
