#include <ros/ros.h>

#include <geometry_msgs/Point.h>
#include <nav_msgs/Path.h>
#include <sandbox_msgs/AprilObject.h>
#include <sandbox_msgs/ChassisCommand.h>
#include <sandbox_msgs/TrackingStatus.h>
#include <sandbox_msgs/Trajectory.h>
#include <sandbox_msgs/TrajectoryPoint.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>

#include <pocket_planner/planner.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <csignal>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include "scene/obstacle_id.h"
#include <memory>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "brs_experiment/path_processing.hpp"
#include "brs_experiment/scene_io.hpp"
#include "brs_experiment/time_parameterization.hpp"
#include "common/math/pose.h"
#include "execution/real_vehicle_experiment_manager.h"
#include "execution/real_vehicle_logger.h"
#include "planning/hybrid_astar/vehicle_parameter.h"
#include "scene/mocap_scene_provider.h"
#include "scene/scenario_manager.h"
#include "visualize/scene_visualizer.h"
#include "visualize/visualization_palette.h"
#include "visualize/visualization_plot.h"
#include "visualize/swept_area_visualizer.h"

namespace fs = std::filesystem;
namespace be = brs_experiment;
using Json = nlohmann::json;

namespace {

volatile std::sig_atomic_t g_shutdown_requested = 0;

void SignalHandler(int) { g_shutdown_requested = 1; }

double SecondsSince(const std::chrono::steady_clock::time_point& start) {
  return std::chrono::duration<double>(std::chrono::steady_clock::now() - start)
      .count();
}

geometry_msgs::Quaternion Quaternion(double yaw) {
  geometry_msgs::Quaternion result;
  result.z = std::sin(0.5 * yaw);
  result.w = std::cos(0.5 * yaw);
  return result;
}

be::Scene ToStoredScene(const scene::SceneSnapshot& snapshot) {
  be::Scene result;
  result.task_id = snapshot.task_id;
  result.frame_id = snapshot.frame_id;
  result.bounds = snapshot.bounds;
  result.start = {snapshot.start.x, snapshot.start.y, snapshot.start.yaw};
  result.goal = {snapshot.goal.x, snapshot.goal.y, snapshot.goal.yaw};
  for (const auto& obstacle : snapshot.obstacles) {
    result.obstacles.push_back({obstacle.id, obstacle.x, obstacle.y,
                                obstacle.yaw, obstacle.length,
                                obstacle.width});
  }
  return result;
}

scene::SceneSnapshot FromStoredScene(const be::Scene& source) {
  scene::SceneSnapshot result;
  result.task_id = source.task_id;
  result.frame_id = source.frame_id;
  result.bounds = source.bounds;
  result.start = {source.start.x, source.start.y, source.start.yaw};
  result.goal = {source.goal.x, source.goal.y, source.goal.yaw};
  for (const auto& obstacle : source.obstacles) {
    result.obstacles.push_back({obstacle.id, obstacle.x, obstacle.y,
                                obstacle.yaw, obstacle.length,
                                obstacle.width});
  }
  return result;
}

Json Polygon(const scene::SceneObstacle& obstacle) {
    Json vertices = Json::array();
    const auto polygon = obstacle.polygon();
    for (const auto& point : polygon.points())
        vertices.push_back({point.x(), point.y()});
    return vertices;
}

class RealVehicleNode {
 public:
  RealVehicleNode() : private_("~") {}

  ~RealVehicleNode() {
    shutting_down_ = true;
    record_closed_loop_history_ = false;
    if (worker_.joinable()) worker_.join();
    PublishSafetyHold();
    logger_.Stop();
    if (task_started_ && manager_ && !terminal_written_)
      Finalize(false, "process_interrupted");
  }

  bool Initialize() {
    if (!LoadConfiguration() || !PrepareProtocol()) return false;
    manager_ = std::make_unique<execution::RealVehicleExperimentManager>(
        manager_configuration_, planner_ == "HA", baseline_);

    scene::SceneSnapshot static_scene;
    static_scene.task_id = scene_id_;
    static_scene.frame_id = frame_id_;
    static_scene.bounds = bounds_;
    static_scene.goal = goal_;
    if (private_.hasParam("static_obstacles") &&
        !ScenarioManager::LoadObstacles(private_, "static_obstacles", bounds_,
                                        &static_scene.obstacles)) return false;
    if (!mocap_.Initialize(private_, static_scene)) return false;
    scene_visualizer_.Initialize(private_, frame_id_, vehicle_,
                                 "/real_vehicle/markers");
    private_.param("visualization/swept_area_resolution",
                   swept_area_resolution_, 0.005);
    std::string swept_area_error;
    if (!swept_area_visualizer_.Initialize(
            vehicle_, swept_area_resolution_, &swept_area_error,
            "actual_vehicle_swept_area", planner_)) {
      ROS_ERROR_STREAM(swept_area_error);
      return false;
    }

    trajectory_publisher_ = private_.advertise<sandbox_msgs::Trajectory>(
        "/traj", 1, true);
    object_publisher_ = private_.advertise<sandbox_msgs::AprilObject>(
        "/object", 10, false);
    estop_publisher_ = private_.advertise<std_msgs::Bool>("/estop", 1, true);
    direct_stop_publisher_ =
        private_.advertise<sandbox_msgs::ChassisCommand>("/chassis", 1, true);
    path_publisher_ = private_.advertise<nav_msgs::Path>(
        planner_ == "BRS" ? "/real_vehicle/reference_path/brs"
                          : "/real_vehicle/reference_path/ha",
        1, true);
    tracking_subscriber_ = private_.subscribe(
        "/tracking_status", 10, &RealVehicleNode::TrackingStatusCallback,
        this);
    authorization_subscriber_ = private_.subscribe(
        "/execution_enable", 1, &RealVehicleNode::AuthorizationCallback,
        this);
    raw_subscriber_ = private_.subscribe(
        "/chassis_raw", 50, &RealVehicleNode::RawCallback, this);
    diagnostics_subscriber_ = private_.subscribe(
        "/chassis/diagnostics", 100, &RealVehicleNode::DiagnosticCallback, this);
    fault_subscriber_ = private_.subscribe(
        "/chassis/fault", 1, &RealVehicleNode::FaultCallback, this);
    command_subscriber_ = private_.subscribe(
        "/chassis", 50, &RealVehicleNode::CommandCallback, this);
    timer_ = private_.createTimer(ros::Duration(0.02),
                                  &RealVehicleNode::Tick, this);
    PublishEstop(true, true);
    PublishDirectStop();
    ROS_WARN("Scene %d %s real-vehicle experiment is SAFE-HOLD. Publish "
             "std_msgs/Bool true once on /execution_enable only after the "
             "scene is clear of people.", scene_id_, planner_.c_str());
    return true;
  }

 private:
  struct PlanningResult {
    bool success = false;
    std::string error;
    Json request;
    Json response;
    be::ProcessedPath path;
    std::vector<be::ReferenceTrajectoryPoint> trajectory;
    double planning_seconds = 0.0;
    double timing_seconds = 0.0;
  };

  bool LoadConfiguration() {
    private_.param("planner", planner_, std::string("BRS"));
    std::transform(planner_.begin(), planner_.end(), planner_.begin(),
                   [](unsigned char c) { return std::toupper(c); });
    if (planner_ != "BRS" && planner_ != "HA") {
      ROS_ERROR("Real-vehicle planner must be BRS or HA, got '%s'",
                planner_.c_str());
      return false;
    }
    private_.param("scene", scene_id_, 1);
    if (scene_id_ <= 0) {
      ROS_ERROR("Scene number must be positive");
      return false;
    }
    private_.param("frame_id", frame_id_, std::string("map"));
    if (!private_.getParam("map/x_min", bounds_[0]) ||
        !private_.getParam("map/x_max", bounds_[1]) ||
        !private_.getParam("map/y_min", bounds_[2]) ||
        !private_.getParam("map/y_max", bounds_[3]) ||
        !private_.getParam("goal/x", goal_.x) ||
        !private_.getParam("goal/y", goal_.y) ||
        !private_.getParam("goal/yaw", goal_.yaw)) {
      ROS_ERROR("Missing real-vehicle bounds or goal parameters");
      return false;
    }
    if (std::abs(bounds_[0]) > 1e-12 ||
        std::abs(bounds_[1] - 2.5) > 1e-12 ||
        std::abs(bounds_[2]) > 1e-12 ||
        std::abs(bounds_[3] - 4.5) > 1e-12 ||
        !std::isfinite(goal_.x) || !std::isfinite(goal_.y) ||
        !std::isfinite(goal_.yaw)) {
      ROS_ERROR("Invalid real-vehicle field bounds or non-finite goal");
      return false;
    }
    auto require = [&](const char* name, double* value) {
      if (private_.getParam(name, *value)) return true;
      ROS_ERROR("Missing parameter %s", name);
      return false;
    };
    if (!require("wheel_base", &vehicle_.wheel_base) ||
        !require("front_hang", &vehicle_.front_hang) ||
        !require("rear_hang", &vehicle_.rear_hang) ||
        !require("width", &vehicle_.width)) return false;
    vehicle_.GenerateDisc();
    private_.param("vehicle/max_steering_angle", max_steering_, 0.3491);
    private_.param("planning/sample_spacing", sample_spacing_, 0.01);
    private_.param("planning/safety_margin", safety_margin_, 0.020);
    private_.param("planning/collision_step", collision_step_, 0.005);
    private_.param("planning/terminal_reverse_distance", terminal_reverse_,
                   0.20);
    private_.param("planning/time_limit", time_limit_, 10.0);
    if (!ValidateGoalGeometry()) return false;
    private_.param("processing/motion_epsilon", motion_epsilon_, 1e-4);
    private_.param("processing/short_segment_threshold", short_threshold_,
                   0.01);
    private_.param("timing/max_forward_speed", timing_.max_forward_speed,
                   0.25);
    private_.param("timing/max_reverse_speed", timing_.max_reverse_speed,
                   0.25);
    private_.param("timing/max_acceleration", timing_.max_acceleration, 0.10);
    private_.param("timing/max_deceleration", timing_.max_deceleration,
                   0.10);
    timing_.motion_epsilon = motion_epsilon_;
    LoadManagerConfiguration();
    private_.param("results_directory", results_root_, std::string());
    private_.param("control_chain_enabled", control_chain_enabled_, false);
    private_.param("require_chassis_driver", require_chassis_driver_, true);
    private_.param("trajectory_validation_timeout",
                   trajectory_validation_timeout_, 3.0);
    if (results_root_.empty()) {
      ROS_ERROR("results_directory must be configured");
      return false;
    }
    return true;
  }

  bool ValidateGoalGeometry() const {
    const auto inside_buffered_bounds = [&](const scene::Pose2d& pose) {
      const auto box = vehicle_.GenerateBox(
          common::math::Pose(pose.x, pose.y, pose.yaw));
      return box.min_x() >= bounds_[0] + safety_margin_ &&
             box.max_x() <= bounds_[1] - safety_margin_ &&
             box.min_y() >= bounds_[2] + safety_margin_ &&
             box.max_y() <= bounds_[3] - safety_margin_;
    };
    if (!inside_buffered_bounds(goal_)) {
      ROS_ERROR("Configured goal violates the %.3f m workspace safety buffer",
                safety_margin_);
      return false;
    }
    scene::Pose2d reverse_entry = goal_;
    reverse_entry.x += terminal_reverse_ * std::cos(goal_.yaw);
    reverse_entry.y += terminal_reverse_ * std::sin(goal_.yaw);
    if (!inside_buffered_bounds(reverse_entry)) {
      ROS_ERROR("The %.3f m terminal reverse entry violates the workspace "
                "safety buffer", terminal_reverse_);
      return false;
    }
    ROS_INFO("Configured goal and %.3f m terminal reverse entry pass the %.3f m "
             "workspace safety-buffer check", terminal_reverse_,
             safety_margin_);
    return true;
  }

  void LoadManagerConfiguration() {
    auto& c = manager_configuration_;
    private_.param("experiment/stationary_duration", c.stationary_duration,
                   c.stationary_duration);
    private_.param("experiment/vehicle_stationary_position_threshold",
                   c.vehicle_stationary_position_threshold,
                   c.vehicle_stationary_position_threshold);
    private_.param("experiment/vehicle_stationary_yaw_threshold",
                   c.vehicle_stationary_yaw_threshold,
                   c.vehicle_stationary_yaw_threshold);
    private_.param("experiment/frozen_vehicle_position_threshold",
                   c.frozen_vehicle_position_threshold,
                   c.frozen_vehicle_position_threshold);
    private_.param("experiment/frozen_vehicle_yaw_threshold",
                   c.frozen_vehicle_yaw_threshold,
                   c.frozen_vehicle_yaw_threshold);
    private_.param("experiment/frozen_obstacle_boundary_threshold",
                   c.frozen_obstacle_boundary_threshold,
                   c.frozen_obstacle_boundary_threshold);
    private_.param("experiment/reproduction_position_threshold",
                   c.reproduction_position_threshold,
                   c.reproduction_position_threshold);
    private_.param("experiment/reproduction_yaw_threshold",
                   c.reproduction_yaw_threshold,
                   c.reproduction_yaw_threshold);
    private_.param("experiment/reproduction_obstacle_boundary_threshold",
                   c.reproduction_obstacle_boundary_threshold,
                   c.reproduction_obstacle_boundary_threshold);
  }

  bool PrepareProtocol() {
    scene_directory_ =
        (fs::path(results_root_) / "scene" / std::to_string(scene_id_)).string();
    result_directory_ =
        (fs::path(scene_directory_) / planner_).string();
    const fs::path baseline_file = fs::path(scene_directory_) / "scene.yaml";
    if (planner_ == "BRS") {
      if (fs::exists(scene_directory_)) {
        ROS_ERROR("Scene directory already exists and will not be overwritten: %s",
                  scene_directory_.c_str());
        return false;
      }
    } else {
      if (!fs::is_regular_file(baseline_file) ||
          !fs::is_regular_file(fs::path(scene_directory_) / "BRS" /
                               "summary.json")) {
        ROS_ERROR("HA requires scene.yaml and a completed BRS summary");
        return false;
      }
      if (fs::exists(result_directory_)) {
        ROS_ERROR("HA result directory already exists and will not be overwritten: %s",
                  result_directory_.c_str());
        return false;
      }
      try {
        std::ifstream summary(fs::path(scene_directory_) / "BRS" /
                              "summary.json");
        Json value;
        summary >> value;
        if (!value.value("overall_experiment_success", false)) {
          ROS_ERROR("HA refused because the paired BRS experiment is not successful");
          return false;
        }
      } catch (const std::exception& exception) {
        ROS_ERROR("Invalid BRS summary: %s", exception.what());
        return false;
      }
      be::Scene stored;
      std::string error;
      if (!be::LoadScene(baseline_file.string(), &stored, &error)) {
        ROS_ERROR("Cannot load paired scene: %s", error.c_str());
        return false;
      }
      baseline_ = FromStoredScene(stored);
      const auto& goal = baseline_.goal;
      if (std::hypot(goal.x - goal_.x, goal.y - goal_.y) > 1e-9 ||
          std::abs(std::remainder(goal.yaw - goal_.yaw, 2.0 * M_PI)) > 1e-9) {
        ROS_ERROR("HA goal (%.9f, %.9f, %.9f) differs from BRS (%.9f, %.9f, %.9f). "
                  "Restore the paired goal or record a new BRS scene.",
                  goal_.x, goal_.y, goal_.yaw, goal.x, goal.y, goal.yaw);
        return false;
      }
    }
    return true;
  }

  Json MakeRequest(const scene::SceneSnapshot& snapshot) const {
    Json obstacles = Json::array(), identities = Json::array();
    for (const auto& obstacle : snapshot.obstacles) {
      obstacles.push_back(Polygon(obstacle));
      identities.push_back({{"id", scene::ObstacleId(obstacle.id)}, {"name", obstacle.id}});
    }
    return {
        {"schema_version", 1},
        {"frame_id", snapshot.frame_id},
        {"workspace", {{snapshot.bounds[0], snapshot.bounds[2]},
                       {snapshot.bounds[1], snapshot.bounds[2]},
                       {snapshot.bounds[1], snapshot.bounds[3]},
                       {snapshot.bounds[0], snapshot.bounds[3]}}},
        {"obstacles", obstacles},
        {"obstacle_identities", identities},
        {"start", {snapshot.start.x, snapshot.start.y, snapshot.start.yaw}},
        {"goal", {snapshot.goal.x, snapshot.goal.y, snapshot.goal.yaw}},
        {"vehicle", {{"wheelbase", vehicle_.wheel_base},
                     {"front_from_rear_axle",
                      vehicle_.wheel_base + vehicle_.front_hang},
                     {"rear_from_rear_axle", vehicle_.rear_hang},
                     {"width", vehicle_.width},
                     {"max_steering_angle", max_steering_}}},
        {"planning", {{"sample_spacing", sample_spacing_},
                      {"safety_margin", safety_margin_},
                      {"collision_step", collision_step_},
                      {"terminal_reverse_distance", terminal_reverse_},
                      {"time_limit", time_limit_}}}};
  }

  PlanningResult Plan(const scene::SceneSnapshot& snapshot) const {
    PlanningResult result;
    result.request = MakeRequest(snapshot);
    const auto planning_start = std::chrono::steady_clock::now();
    try {
      result.response = pocket_planner::plan(result.request, planner_);
    } catch (const std::exception& exception) {
      result.response = {{"success", false}, {"status", "exception"},
                         {"message", exception.what()}};
    }
    result.planning_seconds = SecondsSince(planning_start);
    result.success = result.response.value("success", false);
    if (result.success) {
      result.success = be::ProcessPlannerPath(
          result.response, motion_epsilon_, short_threshold_, &result.path,
          &result.error);
    }
    if (result.success) {
      const auto timing_start = std::chrono::steady_clock::now();
      result.success = be::ParameterizeByArcLength(
          result.path, timing_, &result.trajectory, &result.error);
      result.timing_seconds = SecondsSince(timing_start);
    }
    if (!result.success && result.error.empty()) {
      result.error = result.response.value(
          "message", result.response.value("status", "planning_failed"));
    }
    return result;
  }

  bool CreateTaskFiles(const scene::SceneSnapshot& snapshot,
                       std::string* error) {
    try {
      fs::create_directories(scene_directory_);
      if (fs::exists(result_directory_)) {
        *error = "result directory already exists";
        return false;
      }
      fs::create_directory(result_directory_);
      if (planner_ == "BRS") {
        if (!be::SaveScene((fs::path(scene_directory_) / "scene.yaml").string(),
                           ToStoredScene(snapshot), error)) return false;
      }
      if (!be::SaveScene((fs::path(result_directory_) /
                          "scene_actual.yaml").string(),
                         ToStoredScene(snapshot), error)) return false;
      if (planner_ == "HA") SaveReproductionError();
      WriteSummary(false, "planning_started");
      std::ofstream events(fs::path(result_directory_) / "events.log");
      events << std::setprecision(17) << ros::Time::now().toSec()
             << " planning_triggered scene=" << scene_id_
             << " planner=" << planner_ << '\n';
      return true;
    } catch (const std::exception& exception) {
      *error = exception.what();
      return false;
    }
  }

  void SaveReproductionError() const {
    const auto& value = manager_->reproduction_error();
    std::ofstream out(fs::path(result_directory_) / "reproduction_error.yaml");
    out << std::setprecision(17)
        << "position_error: " << value.position << '\n'
        << "position_threshold: "
        << manager_configuration_.reproduction_position_threshold << '\n'
        << "yaw_error: " << value.yaw << '\n'
        << "yaw_threshold: "
        << manager_configuration_.reproduction_yaw_threshold << '\n'
        << "obstacle_boundary_error: " << value.obstacle_boundary << '\n'
        << "obstacle_boundary_threshold: "
        << manager_configuration_.reproduction_obstacle_boundary_threshold
        << '\n' << "worst_obstacle: " << value.worst_obstacle << '\n'
        << "strict_same_scene: " << std::boolalpha << value.changes.empty() << '\n'
        << "boundary_errors_m: " << Json(value.boundary_errors).dump() << '\n'
        << "changes: " << Json(value.changes).dump() << '\n';
    for (const auto& item : value.changes) {
      const auto it = value.boundary_errors.find(item.first);
      const auto delta = it == value.boundary_errors.end()
          ? "N/A" : std::to_string(it->second) + " m";
      ROS_WARN("HA non-strict comparison: obstacle ID %s %s, boundary error %s",
               item.first.c_str(), item.second.c_str(), delta.c_str());
    }
    if (!out.flush()) throw std::runtime_error("Cannot save reproduction errors");
  }

  void SavePlanningResult(const PlanningResult& result) const {
    std::ofstream(fs::path(result_directory_) / "request.json")
        << std::setw(2) << result.request << '\n';
    std::ofstream(fs::path(result_directory_) / "raw_planner_response.json")
        << std::setw(2) << result.response << '\n';
    std::ofstream path(fs::path(result_directory_) / "processed_path.csv");
    path << "s,x,y,yaw,kappa,direction\n" << std::setprecision(17);
    for (const auto& point : result.path.points)
      path << point.s << ',' << point.x << ',' << point.y << ',' << point.yaw
           << ',' << point.kappa << ',' << point.direction << '\n';
    std::ofstream events(fs::path(result_directory_) / "path_events.csv");
    events << "s,x,y,yaw,before,after,kappa_before,kappa_after,type,retained,note\n"
           << std::setprecision(17);
    for (const auto& event : result.path.events)
      events << event.s << ',' << event.x << ',' << event.y << ',' << event.yaw
             << ',' << event.before << ',' << event.after << ','
             << event.kappa_before << ',' << event.kappa_after << ','
             << event.type << ',' << event.retained << ',' << event.note << '\n';
    std::ofstream trajectory(fs::path(result_directory_) / "open_loop.csv");
    trajectory << "time,x,y,yaw,velocity,acceleration,gear\n"
               << std::setprecision(17);
    for (const auto& point : result.trajectory)
      trajectory << point.time << ',' << point.x << ',' << point.y << ','
                 << point.yaw << ',' << point.velocity << ','
                 << point.acceleration << ',' << point.gear << '\n';
  }

  sandbox_msgs::Trajectory MakeTrajectory(
      const PlanningResult& result) const {
    sandbox_msgs::Trajectory message;
    message.header.stamp = ros::Time::now();
    message.header.frame_id = frame_id_;
    message.target = vehicle_id_;
    message.task_id = static_cast<std::uint32_t>(scene_id_);
    message.result_directory = result_directory_;
    message.obstacle_count = static_cast<int>(result.request.at("obstacles").size());
    for (std::size_t i = 0; i < result.trajectory.size(); ++i) {
      const auto& source = result.trajectory[i];
      sandbox_msgs::TrajectoryPoint point;
      point.time = source.time;
      point.x = source.x;
      point.y = source.y;
      point.yaw = source.yaw;
      point.velocity = source.velocity;
      point.acceleration = source.acceleration;
      const int gear = i + 1 < result.trajectory.size()
          ? source.gear : result.trajectory[i - 1].gear;
      point.gear = gear > 0 ? 1 : -1;
      message.points.push_back(point);
    }
    return message;
  }

  void PublishPath(const PlanningResult& result) {
    nav_msgs::Path path;
    path.header.frame_id = frame_id_;
    path.header.stamp = ros::Time::now();
    for (const auto& point : result.path.points) {
      geometry_msgs::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = point.x;
      pose.pose.position.y = point.y;
      pose.pose.position.z = 0.03;
      pose.pose.orientation = Quaternion(point.yaw);
      path.poses.push_back(pose);
    }
    path_publisher_.publish(path);
  }

  void BeginPlanning(const scene::SceneSnapshot& snapshot) {
    std::string error;
    if (!CreateTaskFiles(snapshot, &error)) {
      manager_->Fail("result_setup_failed:" + error);
      Finalize(false, manager_->failure_reason());
      return;
    }
    raw_log_.open(result_directory_ + "/raw_commands.csv");
    driver_log_.open(result_directory_ + "/chassis_diagnostics.csv");
    if (!raw_log_ || !driver_log_) ROS_ERROR("Cannot open command diagnostics");
    raw_log_ << "stamp,target,throttle,steering\n" << std::setprecision(17);
    driver_log_ << "driver_stamp,target,throttle,steering,speed_cm_s,angle_deg,"
                   "payload_bytes,proto_result,serial_bytes,write_calls,zero_writes,"
                   "fault_errno,rx_bytes_total,last_proto_read,rx_errors_total,"
                   "feedback_count,feedback_cm_s,send_end_stamp\n";
    task_started_ = true;
    vehicle_id_ = last_status_.vehicle_id;
    if (!logger_.Start(result_directory_, scene_id_, vehicle_id_, &error)) {
      manager_->Fail("logger_start_failed:" + error);
      Finalize(false, manager_->failure_reason());
      return;
    }
    planning_started_at_ = ros::Time::now();
    worker_ = std::thread([this, snapshot]() {
      auto result = std::make_shared<PlanningResult>(Plan(snapshot));
      std::lock_guard<std::mutex> lock(completion_mutex_);
      completed_ = std::move(result);
    });
  }

  void HandlePlanningCompletion() {
    std::shared_ptr<PlanningResult> result;
    {
      std::lock_guard<std::mutex> lock(completion_mutex_);
      result.swap(completed_);
    }
    if (!result) return;
    if (worker_.joinable()) worker_.join();
    SavePlanningResult(*result);
    planning_seconds_ = result->planning_seconds;
    timing_seconds_ = result->timing_seconds;
    planning_success_ = result->response.value("success", false);
    trajectory_generation_success_ = result->success;
    reference_duration_ = result->trajectory.empty()
        ? 0.0 : result->trajectory.back().time;
    if (manager_->state() !=
        execution::RealVehicleExperimentManager::State::kPlanning) return;
    if (!result->success) {
      manager_->PlanningFinished(false, false, result->error);
      Finalize(false, result->error);
      return;
    }
    std::string chain_error;
    if (!ControlChainReady(&chain_error)) {
      manager_->PlanningFinished(false, false,
                                 "control_chain_not_ready:" + chain_error);
      Finalize(false, manager_->failure_reason());
      return;
    }
    const sandbox_msgs::Trajectory trajectory = MakeTrajectory(*result);
    PublishPath(*result);
    trajectory_publisher_.publish(trajectory);
    trajectory_published_ = true;
    manager_->PlanningFinished(true, true);
    validation_deadline_ = ros::Time::now() +
                           ros::Duration(trajectory_validation_timeout_);
    AppendEvent("trajectory_published_once");
  }

  bool ControlChainReady(std::string* error) const {
    if (serial_fault_) {
      if (error) *error = "serial_fault_restart_required";
      return false;
    }
    if (!control_chain_enabled_) {
      if (error) *error = "disabled_by_launch";
      return false;
    }
    if (trajectory_publisher_.getNumSubscribers() < 1) {
      if (error) *error = "trajectory_controller_missing";
      return false;
    }
    if (object_publisher_.getNumSubscribers() < 1) {
      if (error) *error = "object_consumer_missing";
      return false;
    }
    if (tracking_subscriber_.getNumPublishers() < 1) {
      if (error) *error = "tracking_status_publisher_missing";
      return false;
    }
    // Pure Pursuit and the chassis command guard both subscribe to /estop.
    if (estop_publisher_.getNumSubscribers() < 2) {
      if (error) *error = "estop_chain_incomplete";
      return false;
    }
    // A topic monitor also counts as a subscriber. Require the driver
    // diagnostic publishers too. This only checks the ROS graph.
    if (require_chassis_driver_ &&
        (direct_stop_publisher_.getNumSubscribers() < 2 ||
         diagnostics_subscriber_.getNumPublishers() == 0 ||
         fault_subscriber_.getNumPublishers() == 0)) {
      if (error) *error = "physical_chassis_driver_missing";
      return false;
    }
    return true;
  }

  void AuthorizationCallback(const std_msgs::Bool::ConstPtr& message) {
    const bool next = message && message->data;
    if (next && !authorized_) {
      std::string error;
      if (!ControlChainReady(&error)) {
        ROS_ERROR("Execution authorization rejected: %s", error.c_str());
        return;
      }
      authorized_ = true;
      ROS_WARN("Execution authorized for this launch; authorization cannot "
               "trigger another task.");
      AppendEvent("execution_authorized");
    } else if (!next && authorized_) {
      authorized_ = false;
      if (manager_->state() ==
              execution::RealVehicleExperimentManager::State::kPlanning ||
          manager_->state() == execution::RealVehicleExperimentManager::State::
                                   kWaitingForTrajectoryValidation ||
          manager_->state() ==
              execution::RealVehicleExperimentManager::State::kTracking) {
        manager_->Fail("execution_authorization_revoked");
        PublishSafetyHold();
        Finalize(false, manager_->failure_reason());
      }
    }
  }

  void TrackingStatusCallback(
      const sandbox_msgs::TrackingStatus::ConstPtr& message) {
    if (!message || message->task_id != static_cast<std::uint32_t>(scene_id_) ||
        message->vehicle_id != vehicle_id_ ||
        message->result_directory != result_directory_) {
      ROS_WARN_THROTTLE(1.0, "Ignored stale/mismatched tracking status");
      return;
    }
    const auto state = manager_->state();
    if (message->status == sandbox_msgs::TrackingStatus::VALIDATED &&
        state == execution::RealVehicleExperimentManager::State::
                     kWaitingForTrajectoryValidation) {
      std::string error;
      if (!last_status_.ready || last_status_.vehicle_id != vehicle_id_)
        error = "mocap_invalid_before_execution";
      else if (!manager_->PlanStillCurrent())
        error = "vehicle_or_obstacles_moved_since_current_plan";
      else if (!ControlChainReady(&error))
        error = "control_chain_lost_before_execution:" + error;
      if (!error.empty()) {
        manager_->TrackingFailed(error);
        PublishSafetyHold();
        Finalize(false, manager_->failure_reason());
        return;
      }
      manager_->TrajectoryValidated();
      PublishEstop(false, true);
      AppendEvent("trajectory_validation_passed:" + message->reason);
      return;
    }
    if (state != execution::RealVehicleExperimentManager::State::kTracking &&
        state != execution::RealVehicleExperimentManager::State::
                     kWaitingForTrajectoryValidation)
      return;
    if (message->status == sandbox_msgs::TrackingStatus::STARTED &&
        state == execution::RealVehicleExperimentManager::State::kTracking) {
      tracking_started_at_ = ros::Time::now();
      mocap_tracking_start_ = last_status_.vehicle_stamp;
      AppendEvent("tracking_started:" + message->reason);
    } else if (message->status == sandbox_msgs::TrackingStatus::FAILED) {
      manager_->TrackingFailed("tracking_failed:" + message->reason);
      PublishSafetyHold();
      Finalize(false, manager_->failure_reason());
    } else if (message->status == sandbox_msgs::TrackingStatus::REACHED &&
               state == execution::RealVehicleExperimentManager::State::
                            kTracking) {
      mocap_tracking_end_ = last_status_.vehicle_stamp;
      manager_->TrackingSucceeded();
      PublishSafetyHold();
      Finalize(true, message->reason);
    } else {
      AppendEvent("tracking_status:" + message->reason);
    }
  }

  void RawCallback(const sandbox_msgs::ChassisCommand::ConstPtr& msg) {
    if (task_started_ && !terminal_written_ && raw_log_)
      raw_log_ << ros::Time::now().toSec() << ',' << msg->target << ','
               << msg->throttle << ',' << msg->steering << std::endl;
  }

  void DiagnosticCallback(const std_msgs::String::ConstPtr& msg) {
    if (task_started_ && driver_log_ &&
        (!terminal_written_ || ros::WallTime::now() < diagnostic_deadline_))
      driver_log_ << msg->data << std::endl;
  }

  void FaultCallback(const std_msgs::String::ConstPtr& msg) {
    serial_fault_ = true;
    authorized_ = false;
    PublishSafetyHold();
    ROS_ERROR("Chassis fault: %s. Restart required.", msg->data.c_str());
    if (!task_started_ || terminal_written_) return;
    manager_->Fail("serial_fault:" + msg->data);
    Finalize(false, manager_->failure_reason());
  }

  void CommandCallback(const sandbox_msgs::ChassisCommand::ConstPtr& message) {
    if (message && task_started_)
      logger_.LogCommand(ros::Time::now().toSec(), *message);
  }

  void PublishEstop(bool active, bool force = false) {
    if (!estop_publisher_) return;
    if (!force && estop_published_ && estop_active_ == active) return;
    std_msgs::Bool message;
    message.data = active;
    estop_publisher_.publish(message);
    estop_active_ = active;
    estop_published_ = true;
  }

  void PublishDirectStop() {
    if (!direct_stop_publisher_) return;
    sandbox_msgs::ChassisCommand command;
    command.target = vehicle_id_ >= 0 ? vehicle_id_ : 0;
    command.throttle = 0.0;
    command.steering = 0.0;
    direct_stop_publisher_.publish(command);
  }

  void PublishSafetyHold() {
    PublishEstop(true, true);
    PublishDirectStop();
  }

  void PublishObjects(const scene::SceneSnapshot& snapshot,
                      const scene::MocapSceneProvider::Status& status) {
    if (status.vehicle_fresh && status.vehicle_id >= 0) {
      sandbox_msgs::AprilObject vehicle;
      vehicle.header.stamp = ros::Time::now();
      vehicle.header.frame_id = frame_id_;
      vehicle.type = sandbox_msgs::AprilObject::VEHICLE;
      vehicle.id = status.vehicle_id;
      vehicle.x = snapshot.start.x;
      vehicle.y = snapshot.start.y;
      vehicle.yaw = snapshot.start.yaw;
      object_publisher_.publish(vehicle);
    }
    for (const auto& obstacle : snapshot.obstacles) {
      sandbox_msgs::AprilObject object;
      object.header.stamp = ros::Time::now();
      object.header.frame_id = frame_id_;
      object.type = sandbox_msgs::AprilObject::OBSTACLE;
      object.id = scene::ObstacleId(obstacle.id);
      object.x = obstacle.x;
      object.y = obstacle.y;
      object.yaw = obstacle.yaw;
      const auto polygon = obstacle.polygon();

      for (const auto& point : polygon.points()) {
        geometry_msgs::Point32 output;
        output.x = point.x();
        output.y = point.y();
        object.polygon.points.push_back(output);
      }
      object_publisher_.publish(object);
    }
  }

  void UpdateClosedLoopHistory(
      const scene::SceneSnapshot& snapshot,
      const scene::MocapSceneProvider::Status& status) {
    if (!record_closed_loop_history_ || !status.vehicle_fresh) return;
    geometry_msgs::Point point;
    point.x = snapshot.start.x;
    point.y = snapshot.start.y;
    point.z = 0.015;
    if (closed_loop_history_.empty() ||
        std::hypot(point.x - closed_loop_history_.back().x,
                   point.y - closed_loop_history_.back().y) >= 0.005) {
      closed_loop_history_.push_back(point);
    }

    // Sample the actual footprint independently of the centerline so that
    // heading changes also contribute to the swept area.
    optimizer::TrajectoryNode pose{};
    pose.x = snapshot.start.x;
    pose.y = snapshot.start.y;
    pose.theta = snapshot.start.yaw;
    const double radius = std::hypot(
        std::max(vehicle_.wheel_base + vehicle_.front_hang, vehicle_.rear_hang),
        vehicle_.width * 0.5);
    const double yaw_delta = std::remainder(
        pose.theta - last_swept_pose_.theta, 2.0 * M_PI);
    if (!has_last_swept_pose_ ||
        std::hypot(pose.x - last_swept_pose_.x,
                   pose.y - last_swept_pose_.y) + radius * std::abs(yaw_delta)
            >= swept_area_resolution_) {
      // Use one color per planner, independent of driving direction.
      swept_area_visualizer_.Update(pose, true);
      last_swept_pose_ = pose;
      has_last_swept_pose_ = true;
    }
  }

  void PublishVisualization(const scene::SceneSnapshot& snapshot,
                            double now) {
    scene_visualizer_.QueueMap(snapshot);
    scene_visualizer_.QueueObstacles(snapshot);
    scene_visualizer_.QueueGoal(goal_);
    if (planner_ == "HA") scene_visualizer_.QueueStart(baseline_.start, true);
    const std::string vehicle_label = last_status_.vehicle_id >= 0
        ? "VEHICLE " + std::to_string(last_status_.vehicle_id)
        : "VEHICLE";
    scene_visualizer_.QueueVehicle(snapshot.start, vehicle_label);

    if (closed_loop_history_.size() >= 2) {
      std::vector<double> x;
      std::vector<double> y;
      x.reserve(closed_loop_history_.size());
      y.reserve(closed_loop_history_.size());
      for (const auto& point : closed_loop_history_) {
        x.push_back(point.x);
        y.push_back(point.y);
      }
      VisualizationPlot::Plot(
          x, y, 0.018, visualization::palette::PlannerReverse(planner_), 0,
          "actual_vehicle_trail");
    }
    std::ostringstream label;
    label << "Scene " << scene_id_ << " | " << planner_;

    if (manager_->state() ==
      execution::RealVehicleExperimentManager::State::kWaitingForStationary) {
      label << "\n"
        << std::fixed << std::setprecision(1)
        << manager_->stationary_remaining(now) << " s";
    }

    label << "\n" << manager_->StateName();
    const auto& e = manager_->reproduction_error();
    if (planner_ == "HA" && e.valid && !task_started_) {
      label << std::fixed << std::setprecision(3)
            << "\nStart error " << e.position << " m / " << e.yaw << " rad";
      if (!e.changes.empty()) label << " | non-strict";
      if (!e.within_limits)
        ROS_WARN_THROTTLE(2, "HA start: %.4f / %.4f m, %.4f / %.4f rad",
                          e.position, manager_configuration_.reproduction_position_threshold,
                          e.yaw, manager_configuration_.reproduction_yaw_threshold);
    }
    scene_visualizer_.QueuePlanningStage(bounds_, label.str());

    swept_area_visualizer_.QueueDirtyMarkers();
    scene_visualizer_.Trigger();
  }

  void Tick(const ros::TimerEvent&) {
    if (g_shutdown_requested) {
      record_closed_loop_history_ = false;
      PublishSafetyHold();
      logger_.Stop();
      ros::shutdown();
      return;
    }
    scene::SceneSnapshot snapshot;
    scene::MocapSceneProvider::Status status;
    mocap_.Snapshot(&snapshot, &status);
    if (status.ready && !task_started_ && !snapshot.Validate(vehicle_, &status.message))
      status.ready = false;
    if (task_started_ && status.ready && status.vehicle_id != vehicle_id_) {
      status.ready = false;
      status.message = "vehicle ID changed";
    }
    last_status_ = status;
    const bool valid = status.ready;
    PublishObjects(snapshot, status);
    const double now = ros::Time::now().toSec();
    manager_->Observe(snapshot, valid, authorized_, now);
    HandlePlanningCompletion();
    if (manager_->state() == execution::RealVehicleExperimentManager::State::
                                 kWaitingForTrajectoryValidation &&
        !validation_deadline_.isZero() &&
        ros::Time::now() > validation_deadline_) {
      manager_->TrackingFailed("trajectory_validation_timeout");
      PublishSafetyHold();
      Finalize(false, manager_->failure_reason());
    }
    UpdateClosedLoopHistory(snapshot, status);
    PublishVisualization(snapshot, now);
    if (task_started_ && status.vehicle_fresh)
      logger_.LogPose(status.vehicle_stamp > 0.0 ? status.vehicle_stamp : now,
                      snapshot.start);
    if (manager_->state() ==
            execution::RealVehicleExperimentManager::State::kFailed &&
        !terminal_written_) {
      PublishSafetyHold();
      Finalize(false, manager_->failure_reason());
    }
    if (manager_->state() ==
        execution::RealVehicleExperimentManager::State::kReadyToPlan) {
      scene::SceneSnapshot frozen;
      if (manager_->BeginPlanning(&frozen)) {
        closed_loop_history_.clear();
        swept_area_visualizer_.Clear();
        has_last_swept_pose_ = false;
        record_closed_loop_history_ = true;
        BeginPlanning(frozen);
      }
    }
    if (manager_->state() ==
        execution::RealVehicleExperimentManager::State::kWaitingForStationary)
      ROS_INFO_THROTTLE(1, "Waiting for stationary vehicle: %.1f s remaining",
                        manager_->stationary_remaining(now));
    if (!valid) {
      ROS_WARN_THROTTLE(2.0,
          "Scene not ready: %s (fresh mocap obstacles=%zu)",
          status.message.c_str(), status.obstacle_count);
    }
  }

  void AppendEvent(const std::string& value) const {
    if (result_directory_.empty() || !fs::exists(result_directory_)) return;
    std::ofstream out(fs::path(result_directory_) / "events.log",
                      std::ios::app);
    out << std::setprecision(17) << ros::Time::now().toSec() << ' ' << value
        << '\n';
  }

  void WriteSummary(bool success, const std::string& reason) const {
    if (result_directory_.empty() || !fs::exists(result_directory_)) return;
    Json summary = {
        {"scene", scene_id_},
        {"planner", planner_},
        {"planning_triggered", manager_ && manager_->planning_triggered()},
        {"trajectory_published", trajectory_published_},
        {"planning_success", planning_success_},
        {"trajectory_generation_success", trajectory_generation_success_},
        {"tracking_success", success},
        {"overall_experiment_success", success},
        {"terminal_reason", reason},
        {"planning_seconds", planning_seconds_},
        {"time_parameterization_seconds", timing_seconds_},
        {"reference_duration_seconds", reference_duration_},
        {"tracking_execution_seconds",
         tracking_started_at_.isZero()
             ? 0.0 : (ros::Time::now() - tracking_started_at_).toSec()},
        {"mocap_tracking_start", mocap_tracking_start_},
        {"mocap_tracking_end", mocap_tracking_end_}};
    if (planner_ == "HA" && manager_) {
      const auto& e = manager_->reproduction_error();
      summary["strict_same_scene"] = e.valid && e.within_limits && e.changes.empty();
      summary["obstacle_changes"] = e.changes;
      summary["obstacle_boundary_errors_m"] = e.boundary_errors;
    }
    std::ofstream(fs::path(result_directory_) / "summary.json")
        << std::setw(2) << summary << '\n';
  }

  void Finalize(bool success, const std::string& reason) {
    record_closed_loop_history_ = false;
    if (terminal_written_) return;
    terminal_written_ = true;
    diagnostic_deadline_ = ros::WallTime::now() + ros::WallDuration(0.5);
    PublishSafetyHold();
    logger_.Stop();
    AppendEvent(std::string("terminal success=") +
                (success ? "true " : "false ") + reason);
    WriteSummary(success, reason);
    if (success) {
      ROS_INFO("Scene %d %s terminal: %s. Restart is required for another run.",
               scene_id_, planner_.c_str(), reason.c_str());
    } else {
      ROS_ERROR("Scene %d %s terminal: %s. Restart is required for another run.",
                scene_id_, planner_.c_str(), reason.c_str());
    }
  }

  ros::NodeHandle private_;
  ros::Publisher trajectory_publisher_, object_publisher_, estop_publisher_;
  ros::Publisher direct_stop_publisher_;
  ros::Publisher path_publisher_;
  ros::Subscriber tracking_subscriber_, authorization_subscriber_;
  ros::Subscriber raw_subscriber_, diagnostics_subscriber_, fault_subscriber_;
  std::ofstream raw_log_, driver_log_;
  ros::WallTime diagnostic_deadline_;
  bool serial_fault_ = false;
  ros::Subscriber command_subscriber_;
  ros::Timer timer_;
  scene::MocapSceneProvider mocap_;
  visualization::SceneVisualizer scene_visualizer_;
  visualization::SweptAreaVisualizer swept_area_visualizer_;
  double swept_area_resolution_ = 0.005;
  optimizer::TrajectoryNode last_swept_pose_{};
  bool has_last_swept_pose_ = false;
  execution::RealVehicleLogger logger_;
  std::unique_ptr<execution::RealVehicleExperimentManager> manager_;
  execution::RealVehicleExperimentManager::Configuration
      manager_configuration_;
  scene::MocapSceneProvider::Status last_status_;
  scene::SceneSnapshot baseline_;
  VehicleParameter vehicle_;
  be::TimingParameters timing_;
  std::array<double, 4> bounds_{{0.0, 2.5, 0.0, 4.5}};
  scene::Pose2d goal_;
  std::string planner_ = "BRS";
  std::string frame_id_ = "map";
  std::string results_root_, scene_directory_, result_directory_;
  int scene_id_ = 1;
  int vehicle_id_ = -1;
  double max_steering_ = 0.3491;
  double sample_spacing_ = 0.01, safety_margin_ = 0.020;
  double collision_step_ = 0.005, terminal_reverse_ = 0.20;
  double time_limit_ = 10.0, motion_epsilon_ = 1e-4;
  double short_threshold_ = 0.01;
  bool authorized_ = false, task_started_ = false;
  bool record_closed_loop_history_ = false;
  bool control_chain_enabled_ = false;
  bool require_chassis_driver_ = true;
  bool trajectory_published_ = false, terminal_written_ = false;
  bool estop_active_ = true, estop_published_ = false;
  std::atomic<bool> shutting_down_{false};
  ros::Time planning_started_at_, tracking_started_at_, validation_deadline_;
  double trajectory_validation_timeout_ = 3.0;
  double planning_seconds_ = 0.0, timing_seconds_ = 0.0;
  double reference_duration_ = 0.0;
  double mocap_tracking_start_ = 0.0, mocap_tracking_end_ = 0.0;
  bool planning_success_ = false, trajectory_generation_success_ = false;
  std::thread worker_;
  std::mutex completion_mutex_;
  std::shared_ptr<PlanningResult> completed_;
  std::vector<geometry_msgs::Point> closed_loop_history_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "brs_real_vehicle", ros::init_options::NoSigintHandler);
  std::signal(SIGINT, SignalHandler);
  std::signal(SIGTERM, SignalHandler);
  RealVehicleNode node;
  if (!node.Initialize()) return 1;
  ros::spin();
  return 0;
}
