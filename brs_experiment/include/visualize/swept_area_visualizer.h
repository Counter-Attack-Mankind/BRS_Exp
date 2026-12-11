#pragma once

#include <cstddef>
#include <cstdint>
#include <limits>
#include <string>
#include <unordered_set>
#include <vector>

#include "common/math/vec2d.h"
#include "planning/hybrid_astar/vehicle_parameter.h"
#include "optimizer/trajectory.h"

namespace visualization {

class SweptAreaVisualizer {
 public:
  bool Initialize(const VehicleParameter& vehicle, double resolution,
                  std::string* error,
                  std::string marker_namespace = "trajectory_swept_area",
                  std::string planner = "BRS");
  void Update(const optimizer::TrajectoryNode& pose, bool forward = true);
  void UpdateAlongTrajectory(const optimizer::Trajectory& trajectory,
                             std::size_t previous_interval,
                             std::size_t current_interval,
                             const optimizer::TrajectoryNode& current_pose);
  void Reset(const optimizer::TrajectoryNode& start_pose,
             bool forward = true);
  void Clear();
  void QueueDirtyMarkers();

  std::size_t cell_count() const {
    return forward_layer_.occupied_cells.size() +
           reverse_layer_.occupied_cells.size();
  }
  std::size_t raster_sample_count() const { return raster_sample_count_; }

 private:
  void AddInterpolatedSweep(const optimizer::TrajectoryNode& first,
                            const optimizer::TrajectoryNode& second,
                            bool forward);
  void RasterizeVehicle(const optimizer::TrajectoryNode& pose, bool forward);
  void AddCell(std::int32_t x_index, std::int32_t y_index, bool forward);
  static std::uint64_t CellKey(std::int32_t x_index,
                               std::int32_t y_index);

  static constexpr std::size_t kCellsPerMarker = 4096;
  VehicleParameter vehicle_;
  double resolution_ = 0.005;
  double vehicle_radius_ = 0.0;
  optimizer::TrajectoryNode previous_pose_;
  bool has_previous_pose_ = false;
  struct DirectionLayer {
    std::unordered_set<std::uint64_t> occupied_cells;
    std::vector<std::vector<common::math::Vec2d>> marker_chunks;
    std::size_t first_dirty_chunk = std::numeric_limits<std::size_t>::max();
    std::size_t published_chunk_count = 0;
  };
  DirectionLayer forward_layer_;
  DirectionLayer reverse_layer_;
  std::size_t raster_sample_count_ = 0;
  std::string marker_namespace_ = "trajectory_swept_area";
  std::string planner_ = "BRS";
};

}  // namespace visualization
