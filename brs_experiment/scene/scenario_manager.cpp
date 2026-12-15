#include "scene/obstacle_id.h"
#include "scene/scenario_manager.h"

#include <cmath>
#include <unordered_set>

#include <XmlRpcValue.h>

#include "common/math/box2d.h"

namespace {

bool ReadNumber(const XmlRpc::XmlRpcValue& value, const std::string& key,
                double* result) {
  if (!value.hasMember(key)) return false;
  const auto& field = value[key];
  if (field.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
    *result = static_cast<double>(field);
    return std::isfinite(*result);
  }
  if (field.getType() == XmlRpc::XmlRpcValue::TypeInt) {
    *result = static_cast<int>(field);
    return true;
  }
  return false;
}

}  // namespace

bool ScenarioManager::Load(const ros::NodeHandle& node) {
  node.param("frame_id", frame_id_, std::string("map"));
  if (!node.getParam("map/x_min", bounds_[0]) ||
      !node.getParam("map/x_max", bounds_[1]) ||
      !node.getParam("map/y_min", bounds_[2]) ||
      !node.getParam("map/y_max", bounds_[3]) ||
      bounds_[0] >= bounds_[1] || bounds_[2] >= bounds_[3]) {
    ROS_ERROR("Invalid or missing map bounds in env.yaml");
    return false;
  }
  if (!node.getParam("goal/x", goal_.x) ||
      !node.getParam("goal/y", goal_.y) ||
      !node.getParam("goal/yaw", goal_.yaw) ||
      !std::isfinite(goal_.x) || !std::isfinite(goal_.y) ||
      !std::isfinite(goal_.yaw)) {
    ROS_ERROR("Invalid or missing goal in env.yaml");
    return false;
  }
  if (std::abs(bounds_[0]) > 1e-12 || std::abs(bounds_[1] - 2.5) > 1e-12 ||
      std::abs(bounds_[2]) > 1e-12 || std::abs(bounds_[3] - 4.5) > 1e-12 ||
      goal_.x < bounds_[0] || goal_.x > bounds_[1] ||
      goal_.y < bounds_[2] || goal_.y > bounds_[3]) {
    ROS_ERROR("Invalid experiment bounds or goal outside the map");
    return false;
  }
  if (!LoadObstacles(node, "obstacles", bounds_, &obstacles_)) return false;
  boundary_ = {{bounds_[0], bounds_[2]}, {bounds_[1], bounds_[2]},
               {bounds_[1], bounds_[3]}, {bounds_[0], bounds_[3]}};
  return true;
}

bool ScenarioManager::LoadObstacles(const ros::NodeHandle& node,
                                    const std::string& key,
                                    const std::array<double, 4>& bounds,
                                    std::vector<Obstacle>* obstacles) {
  XmlRpc::XmlRpcValue values;
  if (!node.getParam(key, values) ||
      values.getType() != XmlRpc::XmlRpcValue::TypeArray) {
    ROS_ERROR("Parameter %s must be an array", key.c_str());
    return false;
  }

  obstacles->clear();
  std::unordered_set<std::string> obstacle_ids;
  for (int i = 0; i < values.size(); ++i) {
    const auto& value = values[i];
    Obstacle obstacle;
    if (value.getType() != XmlRpc::XmlRpcValue::TypeStruct ||
        !value.hasMember("id") ||
        value["id"].getType() != XmlRpc::XmlRpcValue::TypeString ||
        !ReadNumber(value, "length", &obstacle.length) ||
        !ReadNumber(value, "width", &obstacle.width) ||
        !ReadNumber(value, "x", &obstacle.x) ||
        !ReadNumber(value, "y", &obstacle.y) ||
        !ReadNumber(value, "yaw", &obstacle.yaw) ||
        obstacle.length <= 0.0 || obstacle.width <= 0.0) {
      ROS_ERROR("Invalid rectangle in %s at index %d", key.c_str(), i);
      return false;
    }
    obstacle.id = static_cast<std::string>(value["id"]);
    if (obstacle.id.empty() || !obstacle_ids.insert(scene::ObstacleKey(obstacle.id)).second) {
      ROS_ERROR("Obstacle IDs must be non-empty and unique");
      return false;
    }
    const auto polygon = obstacle.polygon();
    if (polygon.min_x() < bounds[0] || polygon.max_x() > bounds[1] ||
        polygon.min_y() < bounds[2] || polygon.max_y() > bounds[3]) {
      ROS_ERROR("Obstacle '%s' lies outside the map", obstacle.id.c_str());
      return false;
    }
    obstacles->push_back(obstacle);
  }
  return true;
}

bool ScenarioManager::SetObstaclePose(const std::string& id, double x,
                                      double y, double yaw) {
  for (auto& obstacle : obstacles_) {
    if (obstacle.id == id) {
      Obstacle candidate = obstacle;
      candidate.x = x;
      candidate.y = y;
      candidate.yaw = yaw;
      const auto polygon = candidate.polygon();
      if (polygon.min_x() < bounds_[0] || polygon.max_x() > bounds_[1] ||
          polygon.min_y() < bounds_[2] || polygon.max_y() > bounds_[3]) {
        return false;
      }
      obstacle.x = x;
      obstacle.y = y;
      obstacle.yaw = yaw;
      return true;
    }
  }
  return false;
}

std::vector<common::math::Polygon2d> ScenarioManager::obstacle_polygons() const {
  std::vector<common::math::Polygon2d> polygons;
  polygons.reserve(obstacles_.size());
  for (const auto& obstacle : obstacles_) polygons.push_back(obstacle.polygon());
  return polygons;
}

scene::SceneSnapshot ScenarioManager::Snapshot(const scene::Pose2d& start,
                                               int task_id) const {
  scene::SceneSnapshot snapshot;
  snapshot.task_id = task_id;
  snapshot.frame_id = frame_id_;
  snapshot.bounds = bounds_;
  snapshot.start = start;
  snapshot.goal = goal_;
  snapshot.obstacles = obstacles_;
  return snapshot;
}
