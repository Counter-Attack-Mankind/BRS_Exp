#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>

namespace brs_experiment {

struct Pose2d { double x = 0.0, y = 0.0, yaw = 0.0; };
struct Obstacle {
  std::string id;
  double x = 0.0, y = 0.0, yaw = 0.0, length = 0.17, width = 0.17;
};
struct Scene {
  int task_id = 0;
  std::string frame_id = "map";
  std::array<double, 4> bounds{{0.0, 2.5, 0.0, 4.5}};  // xmin,xmax,ymin,ymax
  Pose2d start{0.50, 1.25, 0.0};
  Pose2d goal{1.2500, 4.4385, -1.5707963267948966};
  std::vector<Obstacle> obstacles;
};

struct GeometricPoint {
  double s = 0.0, x = 0.0, y = 0.0, yaw = 0.0, kappa = 0.0;
  int direction = 1;  // direction of the interval beginning at this point
};
struct PathEvent {
  double s = 0.0, x = 0.0, y = 0.0, yaw = 0.0;
  int before = 0, after = 0;
  double kappa_before = 0.0, kappa_after = 0.0;
  std::string type, note;
  bool retained = true;
};
struct MotionSegment {
  double s_begin = 0.0;
  double s_end = 0.0;
  int direction = 1;
};
struct ProcessedPath {
  std::vector<GeometricPoint> points;
  std::vector<PathEvent> events;
  // Derived only from nonzero original pieces and true direction changes.
  // Sampling density and curvature events never create segment boundaries.
  std::vector<MotionSegment> motion_segments;
  double length = 0.0;
  double forward_length = 0.0;
  double reverse_length = 0.0;
  int original_gear_changes = 0;
  int gear_changes = 0;
  int curvature_jumps = 0;
  int short_segments = 0;
};
struct ReferenceTrajectoryPoint {
  double time = 0.0, x = 0.0, y = 0.0, yaw = 0.0;
  double velocity = 0.0, acceleration = 0.0;
  int gear = 1;
};
struct TimingParameters {
  double max_forward_speed = 0.25;
  double max_reverse_speed = 0.25;
  double max_acceleration = 0.10;
  double max_deceleration = 0.10;
  double motion_epsilon = 1e-4;
};

}  // namespace brs_experiment
