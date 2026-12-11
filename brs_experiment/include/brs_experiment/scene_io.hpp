#pragma once
#include <string>
#include "brs_experiment/types.hpp"

namespace brs_experiment {
bool LoadScene(const std::string& file, Scene* scene, std::string* error);
bool SaveScene(const std::string& file, const Scene& scene, std::string* error);
}  // namespace brs_experiment
