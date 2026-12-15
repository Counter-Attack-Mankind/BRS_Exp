#include "scene/obstacle_id.h"
#include "scene/mocap_scene_provider.h"

#include <algorithm>
#include <cmath>
#include <limits>
#include <regex>
#include <set>
#include <utility>

#include <ros/master.h>
#include <boost/bind/bind.hpp>
#include <tf2/utils.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include "common/math/math_utils.h"

namespace scene {
namespace {
using boost::placeholders::_1;

bool FinitePose(const geometry_msgs::PoseStamped& pose) {
  const auto& p = pose.pose.position;
  const auto& q = pose.pose.orientation;
  const double quaternion_norm_squared =
      q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w;
  return std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
         std::isfinite(q.x) && std::isfinite(q.y) && std::isfinite(q.z) &&
         std::isfinite(q.w) && std::isfinite(quaternion_norm_squared) &&
         quaternion_norm_squared > 1e-12;
}

double PoseYaw(const geometry_msgs::PoseStamped& pose) {
  auto quaternion = pose.pose.orientation;
  const double norm = std::sqrt(
      quaternion.x * quaternion.x + quaternion.y * quaternion.y +
      quaternion.z * quaternion.z + quaternion.w * quaternion.w);
  quaternion.x /= norm;
  quaternion.y /= norm;
  quaternion.z /= norm;
  quaternion.w /= norm;
  return tf2::getYaw(quaternion);
}

SceneObstacle MinimumAreaObb(const std::string& id,
                             const std::vector<common::math::Vec2d>& points,
                             double padding) {
  SceneObstacle best;
  best.id = id;
  double best_area = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto& a = points[i];
    const auto& b = points[(i + 1) % points.size()];
    const double angle = std::atan2(b.y() - a.y(), b.x() - a.x());
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    double min_u = std::numeric_limits<double>::infinity();
    double max_u = -min_u;
    double min_v = min_u;
    double max_v = -min_u;
    for (const auto& point : points) {
      const double u = c * point.x() + s * point.y();
      const double v = -s * point.x() + c * point.y();
      min_u = std::min(min_u, u);
      max_u = std::max(max_u, u);
      min_v = std::min(min_v, v);
      max_v = std::max(max_v, v);
    }
    const double length = max_u - min_u + 2.0 * padding;
    const double width = max_v - min_v + 2.0 * padding;
    const double area = length * width;
    if (area >= best_area) continue;
    best_area = area;
    const double center_u = 0.5 * (min_u + max_u);
    const double center_v = 0.5 * (min_v + max_v);
    best.x = c * center_u - s * center_v;
    best.y = s * center_u + c * center_v;
    best.yaw = common::math::NormalizeAngle(angle);
    best.length = length;
    best.width = width;
    if (best.width > best.length) {
      std::swap(best.width, best.length);
      best.yaw = common::math::NormalizeAngle(
          best.yaw + 1.57079632679489661923);
    }
    while (best.yaw >= 1.57079632679489661923)
      best.yaw -= 3.14159265358979323846;
    while (best.yaw < -1.57079632679489661923)
      best.yaw += 3.14159265358979323846;
  }
  return best;
}

std::vector<common::math::Vec2d> ConvexHull(
    std::vector<common::math::Vec2d> points) {
  std::sort(points.begin(), points.end(), [](const auto& lhs, const auto& rhs) {
    return lhs.x() == rhs.x() ? lhs.y() < rhs.y() : lhs.x() < rhs.x();
  });
  points.erase(std::unique(points.begin(), points.end(), [](const auto& lhs,
                                                            const auto& rhs) {
                 return std::hypot(lhs.x() - rhs.x(), lhs.y() - rhs.y()) < 1e-9;
               }), points.end());
  if (points.size() < 3) return {};
  auto cross = [](const auto& o, const auto& a, const auto& b) {
    return (a.x() - o.x()) * (b.y() - o.y()) -
           (a.y() - o.y()) * (b.x() - o.x());
  };
  std::vector<common::math::Vec2d> hull(2 * points.size());
  std::size_t k = 0;
  for (const auto& point : points) {
    while (k >= 2 && cross(hull[k - 2], hull[k - 1], point) <= 0.0) --k;
    hull[k++] = point;
  }
  const std::size_t lower = k + 1;
  for (auto it = points.rbegin() + 1; it != points.rend(); ++it) {
    while (k >= lower && cross(hull[k - 2], hull[k - 1], *it) <= 0.0) --k;
    hull[k++] = *it;
  }
  hull.resize(k - 1);
  return hull;
}

}  // namespace

bool MocapSceneProvider::Initialize(ros::NodeHandle& node,
                                    const SceneSnapshot& static_scene) {
  static_scene_ = static_scene;
  node.param("mocap/vrpn_namespace", vrpn_namespace_, vrpn_namespace_);
  node.param("mocap/position_scale", position_scale_, position_scale_);
  node.param("mocap/map_rotation", rotation_, rotation_);
  node.param("mocap/map_translation_x", translation_x_, translation_x_);
  node.param("mocap/map_translation_y", translation_y_, translation_y_);
  node.param("mocap/vehicle_yaw_offset", yaw_offset_, yaw_offset_);
  node.param("mocap/body_to_rear_axle_x", body_to_rear_x_, body_to_rear_x_);
  node.param("mocap/body_to_rear_axle_y", body_to_rear_y_, body_to_rear_y_);
  node.param("mocap/data_timeout", data_timeout_, data_timeout_);
  node.param("mocap/obstacle_padding", obstacle_padding_, obstacle_padding_);
  node.param("mocap/obstacle_geometry_mode", obstacle_geometry_mode_,
             obstacle_geometry_mode_);
  node.param("mocap/obstacle_length", obstacle_length_, obstacle_length_);
  node.param("mocap/obstacle_width", obstacle_width_, obstacle_width_);
  node.param("mocap/obstacle_center_offset_x", obstacle_center_offset_x_,
             obstacle_center_offset_x_);
  node.param("mocap/obstacle_center_offset_y", obstacle_center_offset_y_,
             obstacle_center_offset_y_);
  node.param("mocap/obstacle_yaw_offset", obstacle_yaw_offset_,
             obstacle_yaw_offset_);
  node.param("mocap/minimum_obstacle_markers", minimum_obstacle_markers_,
             minimum_obstacle_markers_);
  node.param("mocap/use_vehicle_rear_marker", use_vehicle_rear_marker_,
             use_vehicle_rear_marker_);
  node.param("mocap/allow_empty_obstacles", allow_empty_obstacles_,
             allow_empty_obstacles_);
  if (obstacle_geometry_mode_ != "rigid_body" &&
      obstacle_geometry_mode_ != "marker_obb") {
    ROS_ERROR("mocap/obstacle_geometry_mode must be 'rigid_body' or "
              "'marker_obb', got '%s'", obstacle_geometry_mode_.c_str());
    return false;
  }
  if (!(position_scale_ > 0.0) || !(data_timeout_ > 0.0) ||
      (obstacle_geometry_mode_ == "marker_obb" &&
       minimum_obstacle_markers_ < 3) ||
      (obstacle_geometry_mode_ == "rigid_body" &&
       (!(obstacle_length_ > 0.0) || !std::isfinite(obstacle_length_) ||
        !(obstacle_width_ > 0.0) || !std::isfinite(obstacle_width_) ||
        !std::isfinite(obstacle_center_offset_x_) ||
        !std::isfinite(obstacle_center_offset_y_) ||
        !std::isfinite(obstacle_yaw_offset_)))) {
    ROS_ERROR("Invalid mocap scale, timeout, or obstacle geometry parameters");
    return false;
  }
  node.param("mocap/obstacle_debug", debug_, false);
  node.param("mocap/obstacle_debug_period", debug_period_, 1.0);
  XmlRpc::XmlRpcValue ids;
  if (!node.getParam("mocap/expected_obstacle_ids", ids) ||
      ids.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      (ids.size() == 0 && !allow_empty_obstacles_) ||
      !std::isfinite(debug_period_) || debug_period_ <= 0) {
    ROS_ERROR("Check mocap/expected_obstacle_ids and obstacle_debug_period");
    return false;
  }
  for (int i = 0; i < ids.size(); ++i) {
    if (ids[i].getType() != XmlRpc::XmlRpcValue::TypeInt) {
      ROS_ERROR("Expected obstacle IDs must be integers");
      return false;
    }
    const int id = static_cast<int>(ids[i]);
    if (id < 0 || id == std::numeric_limits<int>::max() ||
        !expected_.insert(id).second) {
      ROS_ERROR("Invalid or duplicate expected obstacle ID %d", id);
      return false;
    }
    Geometry g{obstacle_length_, obstacle_width_, obstacle_yaw_offset_,
               obstacle_center_offset_x_, obstacle_center_offset_y_};
    const auto prefix = "mocap/obstacle_geometry/Obs" + std::to_string(id) + "/";
    auto load = [&](const std::string& field, double& value) {
      return !node.hasParam(prefix + field) ||
          (node.getParam(prefix + field, value) && std::isfinite(value));
    };
    if (!load("length", g.length) || !load("width", g.width) ||
        !load("yaw_offset", g.yaw) || !load("center_offset_x", g.x) ||
        !load("center_offset_y", g.y) || g.length <= 0 || g.width <= 0) {
      ROS_ERROR("Invalid geometry for Obs%d", id);
      return false;
    }
    geometry_[id] = g;
  }
  std::set<int> static_ids;
  for (const auto& obstacle : static_scene_.obstacles) {
    const int id = ObstacleId(obstacle.id);
    if (id < 0 || expected_.count(id) || !static_ids.insert(id).second) {
      ROS_ERROR("Invalid, duplicate or mocap-conflicting static ID '%s' (use StaticN)",
                obstacle.id.c_str());
      return false;
    }
  }
  discovery_timer_ = node.createTimer(ros::Duration(0.5),
      &MocapSceneProvider::DiscoverTopics, this);
  geometry_timer_ = node.createTimer(ros::Duration(0.02),
      [this](const ros::TimerEvent&) { RefreshGeometry(ros::Time::now()); });
  return true;
}

void MocapSceneProvider::DiscoverTopics(const ros::TimerEvent&) {
  ros::master::V_TopicInfo topics;
  if (!ros::master::getTopics(topics)) {
    ROS_WARN_THROTTLE(2.0, "Cannot query ROS master for VRPN topics");
    return;
  }
  const std::regex vehicle_pattern(".*/Vehicle([0-9]+)/pose$");
  const std::regex vehicle_marker_pattern(
      ".*/Vehicle([0-9]+)_Marker([0-9]+)/pose$");
  const std::regex obstacle_pattern(
      ".*/Obstacle([0-9]+)_Marker([0-9]+)/pose$");
  const std::regex obstacle_body_pattern(
      ".*/(Obs(?:tacle)?[0-9]+)/pose$", std::regex::icase);
  std::lock_guard<std::mutex> lock(mutex_);
  for (const auto& topic : topics) {
    if (topic.datatype != "geometry_msgs/PoseStamped" ||
        topic.name.rfind(vrpn_namespace_ + "/", 0) != 0 ||
        subscribers_.count(topic.name)) continue;
    std::smatch match;
    if (std::regex_match(topic.name, match, vehicle_marker_pattern)) {
      const int vehicle_id = std::stoi(match[1]);
      const int marker_id = std::stoi(match[2]);
      vehicle_markers_[vehicle_id][marker_id];
      subscribers_[topic.name] = ros::NodeHandle().subscribe<geometry_msgs::PoseStamped>(
          topic.name, 1, boost::bind(
              &MocapSceneProvider::VehicleMarkerCallback, this,
              vehicle_id, marker_id, _1));
      ++revision_;
      ROS_INFO("Discovered vehicle %d rear-reference candidate marker %d on %s",
               vehicle_id, marker_id, topic.name.c_str());
    } else if (std::regex_match(topic.name, match, vehicle_pattern)) {
      const int id = std::stoi(match[1]);
      vehicles_[id];
      subscribers_[topic.name] = ros::NodeHandle().subscribe<geometry_msgs::PoseStamped>(
          topic.name, 1, boost::bind(&MocapSceneProvider::VehicleCallback,
                                    this, id, _1));
      ++revision_;
      ROS_INFO("Discovered mocap vehicle %d on %s", id, topic.name.c_str());
    } else if (obstacle_geometry_mode_ == "rigid_body" &&
               std::regex_match(topic.name, match, obstacle_body_pattern)) {
      const int obstacle_id = ObstacleId(match[1]);
      if (obstacle_id < 0) {
        ROS_ERROR_THROTTLE(2, "Out-of-range obstacle ID on %s", topic.name.c_str());
      }
      subscribers_[topic.name] =
          ros::NodeHandle().subscribe<geometry_msgs::PoseStamped>(
              topic.name, 1,
              boost::bind(&MocapSceneProvider::ObstacleCallback, this,
                          obstacle_id, topic.name, _1));
      ++revision_;
      ROS_INFO("Discovered obstacle %d rigid body on %s", obstacle_id,
               topic.name.c_str());
    } else if (obstacle_geometry_mode_ == "marker_obb" &&
               std::regex_match(topic.name, match, obstacle_pattern)) {
      const int obstacle_id = std::stoi(match[1]);
      const int marker_id = std::stoi(match[2]);
      obstacles_[obstacle_id].markers[marker_id];
      subscribers_[topic.name] = ros::NodeHandle().subscribe<geometry_msgs::PoseStamped>(
          topic.name, 1, boost::bind(&MocapSceneProvider::MarkerCallback,
                                    this, obstacle_id, marker_id, _1));
      ++revision_;
      ROS_INFO("Discovered obstacle %d marker %d on %s", obstacle_id,
               marker_id, topic.name.c_str());
    }
  }
}

void MocapSceneProvider::ObstacleCallback(
    int obstacle_id, const std::string& topic,
    const geometry_msgs::PoseStamped::ConstPtr& message) {
  if (!message || !FinitePose(*message)) return;
  std::lock_guard<std::mutex> lock(mutex_);
  auto& sample = obstacles_[obstacle_id].bodies[topic];
  sample.pose = *message;
  sample.received = ros::Time::now();
  sample.seen = true;
}

void MocapSceneProvider::VehicleMarkerCallback(
    int vehicle_id, int marker_id,
    const geometry_msgs::PoseStamped::ConstPtr& message) {
  if (!message || !FinitePose(*message)) return;
  std::lock_guard<std::mutex> lock(mutex_);
  auto& sample = vehicle_markers_[vehicle_id][marker_id];
  sample.pose = *message;
  sample.received = ros::Time::now();
  sample.seen = true;
}

void MocapSceneProvider::VehicleCallback(
    int id, const geometry_msgs::PoseStamped::ConstPtr& message) {
  if (!message || !FinitePose(*message)) return;
  std::lock_guard<std::mutex> lock(mutex_);
  auto& sample = vehicles_[id];
  sample.pose = *message;
  sample.received = ros::Time::now();
  sample.seen = true;
}

void MocapSceneProvider::MarkerCallback(
    int obstacle_id, int marker_id,
    const geometry_msgs::PoseStamped::ConstPtr& message) {
  if (!message || !FinitePose(*message)) return;
  std::lock_guard<std::mutex> lock(mutex_);
  auto& sample = obstacles_[obstacle_id].markers[marker_id];
  sample.pose = *message;
  sample.received = ros::Time::now();
  sample.seen = true;
}

common::math::Vec2d MocapSceneProvider::TransformPoint(double x,
                                                       double y) const {
  x *= position_scale_;
  y *= position_scale_;
  const double c = std::cos(rotation_);
  const double s = std::sin(rotation_);
  return {c * x - s * y + translation_x_,
          s * x + c * y + translation_y_};
}

Pose2d MocapSceneProvider::TransformVehicle(
    int vehicle_id, const geometry_msgs::PoseStamped& pose,
    const ros::Time& now) const {
  const auto point = TransformPoint(pose.pose.position.x, pose.pose.position.y);
  const double yaw = common::math::NormalizeAngle(
      tf2::getYaw(pose.pose.orientation) + rotation_ + yaw_offset_);
  const double c = std::cos(yaw);
  const double s = std::sin(yaw);
  common::math::Vec2d reference = point;
  if (use_vehicle_rear_marker_) {
    const auto vehicle = vehicle_markers_.find(vehicle_id);
    double minimum_projection = std::numeric_limits<double>::infinity();
    if (vehicle != vehicle_markers_.end()) {
      for (const auto& marker : vehicle->second) {
        if (!marker.second.seen ||
            (now - marker.second.received).toSec() > data_timeout_) continue;
        const auto candidate = TransformPoint(
            marker.second.pose.pose.position.x,
            marker.second.pose.pose.position.y);
        const double projection = candidate.x() * c + candidate.y() * s;
        if (projection < minimum_projection) {
          minimum_projection = projection;
          reference = candidate;
        }
      }
    }
  }
  return {reference.x() + c * body_to_rear_x_ - s * body_to_rear_y_,
          reference.y() + s * body_to_rear_x_ + c * body_to_rear_y_, yaw};
}

void MocapSceneProvider::RefreshGeometry(const ros::Time& now) {
  std::lock_guard<std::mutex> lock(mutex_);
  identity_error_.clear();
  for (auto& entry : obstacles_) {
    if (obstacle_geometry_mode_ == "rigid_body") {
      const auto& bodies = entry.second.bodies;
      auto active = bodies.end();
      for (auto it = bodies.begin(); it != bodies.end(); ++it) {
        if (!it->second.seen || (now - it->second.received).toSec() > data_timeout_)
          continue;
        if (active != bodies.end()) {
          identity_error_ = "duplicate ID " + std::to_string(entry.first) +
              " on " + active->first + " and " + it->first;
          active = bodies.end();
          break;
        }
        active = it;
      }
      if (active == bodies.end() || !expected_.count(entry.first))
        entry.second.has_geometry = false;
      if (active == bodies.end()) continue;
      const auto& sample = active->second;
      const auto& topic = active->first;
      const auto end = topic.rfind('/');
      const auto start = topic.rfind('/', end - 1) + 1;
      const auto name = topic.substr(start, end - start);
      if (!expected_.count(entry.first)) {
        identity_error_ = "unexpected obstacle " + name;
        continue;
      }
      const auto& g = geometry_.at(entry.first);
      const auto rigid_center = TransformPoint(sample.pose.pose.position.x,
                                               sample.pose.pose.position.y);
      const double rigid_yaw = common::math::NormalizeAngle(
          PoseYaw(sample.pose) + rotation_);
      const double c = std::cos(rigid_yaw);
      const double s = std::sin(rigid_yaw);
      SceneObstacle geometry;
      geometry.id = name;
      geometry.x = rigid_center.x() + c * g.x - s * g.y;
      geometry.y = rigid_center.y() + s * g.x + c * g.y;
      geometry.yaw = common::math::NormalizeAngle(rigid_yaw + g.yaw);
      geometry.length = g.length;
      geometry.width = g.width;
      if (debug_ && (now - entry.second.last_log).toSec() >= debug_period_) {
        const auto& q = sample.pose.pose.orientation;
        ROS_INFO("[Obs] %s id=%d center=(%.4f,%.4f) q_xyzw=(%.5f,%.5f,%.5f,%.5f) "
                 "raw_yaw=%.5f final_yaw=%.5f LxW=%.3fx%.3f",
                 name.c_str(), entry.first, geometry.x, geometry.y, q.x, q.y,
                 q.z, q.w, PoseYaw(sample.pose), geometry.yaw, g.length, g.width);
        entry.second.last_log = now;
      }
      const bool changed = !entry.second.has_geometry ||
          std::hypot(geometry.x - entry.second.last_geometry.x,
                     geometry.y - entry.second.last_geometry.y) > 1e-4 ||
          std::abs(common::math::NormalizeAngle(
              geometry.yaw - entry.second.last_geometry.yaw)) > 1e-3;
      entry.second.last_geometry = geometry;
      entry.second.last_geometry_time = sample.received;
      entry.second.has_geometry = true;
      if (changed) ++revision_;
      continue;
    }
    std::vector<common::math::Vec2d> points;
    bool all_markers_fresh = !entry.second.markers.empty();
    for (const auto& marker : entry.second.markers) {
      const auto& sample = marker.second;
      if (!sample.seen || (now - sample.received).toSec() > data_timeout_) {
        all_markers_fresh = false;
        continue;
      }
      points.push_back(TransformPoint(sample.pose.pose.position.x,
                                      sample.pose.pose.position.y));
    }
    if (!all_markers_fresh) continue;
    if (points.size() < static_cast<std::size_t>(minimum_obstacle_markers_))
      continue;
    const auto hull = ConvexHull(std::move(points));
    if (hull.size() < 3) continue;
    SceneObstacle geometry = MinimumAreaObb(
        "obstacle_" + std::to_string(entry.first), hull, obstacle_padding_);
    if (geometry.length <= 1e-4 || geometry.width <= 1e-4) continue;
    const bool changed = !entry.second.has_geometry ||
        std::hypot(geometry.x - entry.second.last_geometry.x,
                   geometry.y - entry.second.last_geometry.y) > 1e-4 ||
        std::abs(common::math::NormalizeAngle(
            geometry.yaw - entry.second.last_geometry.yaw)) > 1e-3 ||
        std::abs(geometry.length - entry.second.last_geometry.length) > 1e-4 ||
        std::abs(geometry.width - entry.second.last_geometry.width) > 1e-4;
    entry.second.last_geometry = geometry;
    entry.second.last_geometry_time = now;
    entry.second.has_geometry = true;
    if (changed) ++revision_;
  }
}

MocapSceneProvider::Status MocapSceneProvider::StatusLocked(
    const ros::Time& now) const {
  Status status;
  status.revision = revision_;
  int vehicle_id = -1;
  int fresh_vehicle_count = 0;
  for (const auto& entry : vehicles_) {
    if (entry.second.seen &&
        (now - entry.second.received).toSec() <= data_timeout_) {
      vehicle_id = entry.first;
      ++fresh_vehicle_count;
    }
  }
  if (fresh_vehicle_count != 1) vehicle_id = -1;
  status.vehicle_id = vehicle_id;
  const auto vehicle = vehicles_.find(vehicle_id);
  status.vehicle_fresh = vehicle != vehicles_.end() && vehicle->second.seen &&
      (now - vehicle->second.received).toSec() <= data_timeout_;
  if (status.vehicle_fresh) {
    status.vehicle_stamp = vehicle->second.pose.header.stamp.toSec();
    if (!(status.vehicle_stamp > 0.0))
      status.vehicle_stamp = vehicle->second.received.toSec();
  }
  if (status.vehicle_fresh && use_vehicle_rear_marker_) {
    bool rear_marker_fresh = false;
    const auto markers = vehicle_markers_.find(vehicle_id);
    if (markers != vehicle_markers_.end()) {
      for (const auto& marker : markers->second) {
        rear_marker_fresh = rear_marker_fresh ||
            (marker.second.seen &&
             (now - marker.second.received).toSec() <= data_timeout_);
      }
    }
    status.vehicle_fresh = rear_marker_fresh;
  }
  std::set<int> missing = expected_;
  std::string problem = identity_error_;
  for (const auto& item : obstacles_) {
    if (!item.second.has_geometry ||
        (now - item.second.last_geometry_time).toSec() > data_timeout_) continue;
    ++status.obstacle_count;
    if (!missing.erase(item.first))
      problem += " unexpected ID " + std::to_string(item.first);
  }
  for (int id : missing) problem += " missing/stale ID " + std::to_string(id);
  status.obstacles_fresh = problem.empty();
  status.ready = status.vehicle_fresh && status.obstacles_fresh;
  if (vehicles_.empty()) status.message = "waiting for VehicleN/pose topic";
  else if (fresh_vehicle_count > 1) status.message =
      "multiple fresh VehicleN topics found; exactly one vehicle is required";
  else if (vehicle_id < 0) status.message = "vehicle pose is stale";
  else if (!status.vehicle_fresh) status.message = "vehicle rear marker missing or stale";
  else if (!problem.empty()) status.message = problem;
  else status.message = "mocap scene ready";
  return status;
}

MocapSceneProvider::Status MocapSceneProvider::GetStatus() const {
  std::lock_guard<std::mutex> lock(mutex_);
  return StatusLocked(ros::Time::now());
}

bool MocapSceneProvider::Snapshot(SceneSnapshot* snapshot,
                                  Status* status) const {
  if (!snapshot) return false;
  std::lock_guard<std::mutex> lock(mutex_);
  const ros::Time now = ros::Time::now();
  const Status current = StatusLocked(now);
  if (status) *status = current;
  *snapshot = static_scene_;
  const auto vehicle = vehicles_.find(current.vehicle_id);
  if (vehicle != vehicles_.end() && vehicle->second.seen)
    snapshot->start = TransformVehicle(current.vehicle_id,
                                       vehicle->second.pose, now);
  for (const auto& obstacle : obstacles_) {
    if (!expected_.count(obstacle.first) || !obstacle.second.has_geometry ||
        (now - obstacle.second.last_geometry_time).toSec() > data_timeout_) continue;
    snapshot->obstacles.push_back(obstacle.second.last_geometry);
  }
  return current.ready;
}

}  // namespace scene

