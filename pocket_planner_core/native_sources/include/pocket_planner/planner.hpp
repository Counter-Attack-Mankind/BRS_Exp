#pragma once
#include <nlohmann/json.hpp>
#include <string>
namespace pocket_planner {
// Input and output use metres/radians. This interface returns geometry and
// exact steering/gear events; it performs no speed or time parameterization.
nlohmann::json plan(const nlohmann::json& request, const std::string& method);
}
