#pragma once
#include <nlohmann/json.hpp>
#include <string>
#include "brs_experiment/types.hpp"

namespace brs_experiment {
bool ProcessPlannerPath(const nlohmann::json& response, double motion_epsilon,
                        double short_segment_threshold, ProcessedPath* output,
                        std::string* error);
}  // namespace brs_experiment
