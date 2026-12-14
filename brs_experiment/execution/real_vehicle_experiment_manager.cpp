#include "scene/obstacle_id.h"
#include "execution/real_vehicle_experiment_manager.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <map>

#include "common/math/math_utils.h"

namespace execution {

RealVehicleExperimentManager::RealVehicleExperimentManager(
    Configuration configuration, bool ha_mode, scene::SceneSnapshot baseline)
    : configuration_(configuration), ha_mode_(ha_mode),
      baseline_(std::move(baseline)) {}

double RealVehicleExperimentManager::PoseDistance(
    const scene::Pose2d& lhs, const scene::Pose2d& rhs) {
  return std::hypot(lhs.x - rhs.x, lhs.y - rhs.y);
}

double RealVehicleExperimentManager::YawDistance(double lhs, double rhs) {
  return std::abs(common::math::NormalizeAngle(lhs - rhs));
}

double RealVehicleExperimentManager::ObstacleBoundaryDistance(
    const scene::SceneObstacle& lhs, const scene::SceneObstacle& rhs) {
  const auto left = lhs.polygon().points();
  const auto right = rhs.polygon().points();
  if (left.size() != 4 || right.size() != 4)
    return std::numeric_limits<double>::infinity();
  double best = std::numeric_limits<double>::infinity();
  for (std::size_t offset = 0; offset < 4; ++offset) {
    for (int direction : {1, -1}) {
      double maximum = 0.0;
      for (std::size_t i = 0; i < 4; ++i) {
        const std::size_t index = static_cast<std::size_t>(
            (static_cast<int>(offset) + direction * static_cast<int>(i) + 8) % 4);
        maximum = std::max(maximum, left[i].DistanceTo(right[index]));
      }
      best = std::min(best, maximum);
    }
  }
  return best;
}

bool RealVehicleExperimentManager::ObstaclesMoved(
    const scene::SceneSnapshot& lhs, const scene::SceneSnapshot& rhs,
    double threshold) const {
  if (lhs.obstacles.size() != rhs.obstacles.size()) return true;
  std::map<std::string, const scene::SceneObstacle*> lookup;
  for (const auto& obstacle : lhs.obstacles) lookup[scene::ObstacleKey(obstacle.id)] = &obstacle;
  for (const auto& obstacle : rhs.obstacles) {
    const auto found = lookup.find(scene::ObstacleKey(obstacle.id));
    if (found == lookup.end() ||
        ObstacleBoundaryDistance(*found->second, obstacle) > threshold)
      return true;
  }
  return false;
}

RealVehicleExperimentManager::ReproductionError
RealVehicleExperimentManager::ComputeReproductionError(
    const scene::SceneSnapshot& snapshot) const {
  ReproductionError error;
  error.valid = true;
  error.position = PoseDistance(snapshot.start, baseline_.start);
  error.yaw = YawDistance(snapshot.start.yaw, baseline_.start.yaw);
  std::map<std::string, const scene::SceneObstacle*> baseline;
  for (const auto& obstacle : baseline_.obstacles)
    baseline.emplace(scene::ObstacleKey(obstacle.id), &obstacle);
  for (const auto& obstacle : snapshot.obstacles) {
    const auto id = scene::ObstacleKey(obstacle.id);
    const auto found = baseline.find(id);
    if (found == baseline.end()) {
      error.changes[id] = "added";
      continue;
    }
    const double distance = ObstacleBoundaryDistance(*found->second, obstacle);
    error.boundary_errors[id] = distance;
    if (distance > error.obstacle_boundary) {
      error.obstacle_boundary = distance;
      error.worst_obstacle = obstacle.id;
    }
    if (distance > configuration_.reproduction_obstacle_boundary_threshold)
      error.changes[id] = "moved_or_resized";
    baseline.erase(found);
  }
  for (const auto& missing : baseline) error.changes[missing.first] = "missing";
  error.within_limits =
      error.position <= configuration_.reproduction_position_threshold &&
      error.yaw <= configuration_.reproduction_yaw_threshold;
  return error;
}

bool RealVehicleExperimentManager::Stationary(
    const scene::SceneSnapshot& lhs, const scene::SceneSnapshot& rhs) const {
  return PoseDistance(lhs.start, rhs.start) <=
             configuration_.vehicle_stationary_position_threshold &&
         YawDistance(lhs.start.yaw, rhs.start.yaw) <=
             configuration_.vehicle_stationary_yaw_threshold;
}

// Compare against this run's measured planning input only at release.
bool RealVehicleExperimentManager::PlanStillCurrent() const {
  return PoseDistance(latest_.start, frozen_.start) <=
             configuration_.frozen_vehicle_position_threshold &&
         YawDistance(latest_.start.yaw, frozen_.start.yaw) <=
             configuration_.frozen_vehicle_yaw_threshold &&
         !ObstaclesMoved(latest_, frozen_,
                         configuration_.frozen_obstacle_boundary_threshold);
}

void RealVehicleExperimentManager::ResetCountdown(
    const scene::SceneSnapshot& snapshot, double now) {
  stable_reference_ = snapshot;
  stable_since_ = now;
  state_ = State::kWaitingForStationary;
}

void RealVehicleExperimentManager::Observe(
    const scene::SceneSnapshot& snapshot, bool data_valid, bool authorized,
    double now) {
  latest_ = snapshot;
  if (state_ == State::kSucceeded || state_ == State::kFailed) return;
  if (!data_valid) {
    if (!planning_triggered_) reproduction_error_.valid = false;
    if (state_ == State::kPlanning ||
        state_ == State::kWaitingForTrajectoryValidation ||
        state_ == State::kTracking) {
      Fail("mocap_data_invalid");
    } else {
      state_ = State::kWaitingForLocalization;
      stable_since_ = now;
    }
    return;
  }
  if (planning_triggered_) return;
  if (ha_mode_) reproduction_error_ = ComputeReproductionError(snapshot);
  if (!authorized) {
    state_ = State::kWaitingForAuthorization;
    stable_since_ = now;
    return;
  }
  if (ha_mode_ && !reproduction_error_.within_limits) {
    state_ = State::kWaitingForReproduction;
    return;
  }
  if (state_ == State::kWaitingForLocalization ||
      state_ == State::kWaitingForAuthorization ||
      state_ == State::kWaitingForReproduction) {
    ResetCountdown(snapshot, now);
    return;
  }
  if (state_ != State::kWaitingForStationary) return;
  if (!Stationary(snapshot, stable_reference_)) {
    ResetCountdown(snapshot, now);
  } else if (now - stable_since_ >= configuration_.stationary_duration) {
    state_ = State::kReadyToPlan;
  }
}

bool RealVehicleExperimentManager::BeginPlanning(scene::SceneSnapshot* frozen) {
  if (state_ != State::kReadyToPlan)
    return false;
  planning_triggered_ = true;
  frozen_ = latest_;
  state_ = State::kPlanning;
  if (frozen) *frozen = frozen_;
  return true;
}

void RealVehicleExperimentManager::PlanningFinished(
    bool success, bool execute, const std::string& reason) {
  if (state_ != State::kPlanning) return;
  if (!success) {
    Fail(reason);
    return;
  }
  state_ = execute ? State::kWaitingForTrajectoryValidation
                   : State::kSucceeded;
}

void RealVehicleExperimentManager::TrajectoryValidated() {
  if (state_ == State::kWaitingForTrajectoryValidation)
    state_ = State::kTracking;
}

void RealVehicleExperimentManager::TrackingSucceeded() {
  if (state_ == State::kTracking) state_ = State::kSucceeded;
}

void RealVehicleExperimentManager::TrackingFailed(const std::string& reason) {
  if (state_ == State::kWaitingForTrajectoryValidation ||
      state_ == State::kTracking)
    Fail(reason);
}

void RealVehicleExperimentManager::Fail(const std::string& reason) {
  failure_reason_ = reason;
  state_ = State::kFailed;
}

double RealVehicleExperimentManager::stationary_remaining(double now) const {
  if (state_ != State::kWaitingForStationary) return 0.0;
  return std::max(0.0, configuration_.stationary_duration -
                           (now - stable_since_));
}

std::string RealVehicleExperimentManager::StateName() const {
  switch (state_) {
    case State::kWaitingForLocalization: return "WAITING FOR LOCALIZATION";
    case State::kWaitingForAuthorization: return "WAITING FOR AUTHORIZATION";
    case State::kWaitingForReproduction: return "ADJUST VEHICLE START";
    case State::kWaitingForStationary: return "STATIONARY COUNTDOWN";
    case State::kReadyToPlan: return "READY TO PLAN";
    case State::kPlanning: return "PLANNING";
    case State::kWaitingForTrajectoryValidation:
      return "WAITING FOR TRAJECTORY VALIDATION";
    case State::kTracking: return "TRACKING";
    case State::kSucceeded: return "EXPERIMENT SUCCEEDED";
    case State::kFailed: return "EXPERIMENT FAILED: " + failure_reason_;
  }
  return "UNKNOWN";
}

}  // namespace execution
