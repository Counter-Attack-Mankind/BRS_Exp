#pragma once

#include <map>
#include <string>

#include "scene/scene_snapshot.h"

namespace execution {

class RealVehicleExperimentManager {
 public:
  enum class State {
    kWaitingForLocalization,
    kWaitingForAuthorization,
    kWaitingForReproduction,
    kWaitingForStationary,
    kReadyToPlan,
    kPlanning,
    kWaitingForTrajectoryValidation,
    kTracking,
    kSucceeded,
    kFailed,
  };

  struct Configuration {
    double stationary_duration = 3.0;
    double vehicle_stationary_position_threshold = 0.002;
    double vehicle_stationary_yaw_threshold = 0.008726646259971648;
    double obstacle_stationary_boundary_threshold = 0.002;
    double frozen_vehicle_position_threshold = 0.003;
    double frozen_vehicle_yaw_threshold = 0.008726646259971648;
    double frozen_obstacle_boundary_threshold = 0.003;
    double reproduction_position_threshold = 0.010;
    double reproduction_yaw_threshold = 0.03490658503988659;
    double reproduction_obstacle_boundary_threshold = 0.005;
  };

  struct ReproductionError {
    double position = 0.0;
    double yaw = 0.0;
    double obstacle_boundary = 0.0;
    std::string worst_obstacle;
    bool valid = false;
    bool within_limits = false;
  };

  RealVehicleExperimentManager(Configuration configuration, bool ha_mode,
                               scene::SceneSnapshot baseline);

  void Observe(const scene::SceneSnapshot& snapshot, bool data_valid,
               bool authorized, double now);
  bool BeginPlanning(scene::SceneSnapshot* frozen);
  void PlanningFinished(bool success, bool execute,
                        const std::string& reason = "planning_failed");
  void TrajectoryValidated();
  void TrackingSucceeded();
  void TrackingFailed(const std::string& reason);
  void Fail(const std::string& reason);

  static double ObstacleBoundaryDistance(const scene::SceneObstacle& lhs,
                                         const scene::SceneObstacle& rhs);
  ReproductionError ComputeReproductionError(
      const scene::SceneSnapshot& snapshot) const;

  State state() const { return state_; }
  bool planning_triggered() const { return planning_triggered_; }
  bool frozen_scene_valid() const { return frozen_scene_valid_; }
  double stationary_remaining(double now) const;
  const std::string& failure_reason() const { return failure_reason_; }
  const ReproductionError& reproduction_error() const {
    return reproduction_error_;
  }
  std::string StateName() const;

 private:
  static double PoseDistance(const scene::Pose2d& lhs,
                             const scene::Pose2d& rhs);
  static double YawDistance(double lhs, double rhs);
  bool ObstaclesMoved(const scene::SceneSnapshot& lhs,
                      const scene::SceneSnapshot& rhs,
                      double threshold) const;
  bool Stationary(const scene::SceneSnapshot& lhs,
                  const scene::SceneSnapshot& rhs) const;
  void ResetCountdown(const scene::SceneSnapshot& snapshot, double now);

  Configuration configuration_;
  bool ha_mode_ = false;
  scene::SceneSnapshot baseline_;
  scene::SceneSnapshot latest_;
  scene::SceneSnapshot stable_reference_;
  scene::SceneSnapshot frozen_;
  State state_ = State::kWaitingForLocalization;
  bool have_latest_ = false;
  bool planning_triggered_ = false;
  bool frozen_scene_valid_ = false;
  double stable_since_ = 0.0;
  std::string failure_reason_;
  ReproductionError reproduction_error_;
};

}  // namespace execution
