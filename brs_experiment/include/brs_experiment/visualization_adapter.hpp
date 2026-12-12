#pragma once

#include <optimizer/trajectory.h>
#include <planning/hybrid_astar/vehicle_parameter.h>
#include <vector>

#include "brs_experiment/types.hpp"

namespace brs_experiment {
optimizer::Trajectory ToVisualizationTrajectory(
    const std::vector<ReferenceTrajectoryPoint>& source,
    const std::vector<GeometricPoint>& geometry,
    const VehicleParameter& vehicle);
}  // namespace brs_experiment
