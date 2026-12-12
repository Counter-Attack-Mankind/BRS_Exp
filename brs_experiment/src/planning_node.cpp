#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/UInt64.h>
#include <nav_msgs/Path.h>
#include <brs_experiment/SetObjectPose.h>
#include <brs_experiment/Trajectory.h>
#include <brs_experiment/TrajectoryPoint.h>
#include <pocket_planner/planner.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <memory>
#include <mutex>
#include <sstream>
#include <thread>
#include <vector>

#include "brs_experiment/path_processing.hpp"
#include "brs_experiment/scene_io.hpp"
#include "brs_experiment/time_parameterization.hpp"
#include "brs_experiment/visualization_adapter.hpp"
#include "scene/scenario_manager.h"
#include "visualize/scene_visualizer.h"
#include "visualize/trajectory_playback_visualizer.h"

namespace fs = std::filesystem;
namespace be = brs_experiment;
using Json = nlohmann::json;

namespace {

geometry_msgs::Quaternion Quaternion(double yaw) {
  geometry_msgs::Quaternion value;
  value.z = std::sin(0.5 * yaw);
  value.w = std::cos(0.5 * yaw);
  return value;
}

Json Polygon(const scene::SceneObstacle& obstacle) {
  Json vertices = Json::array();
  const double c = std::cos(obstacle.yaw);
  const double s = std::sin(obstacle.yaw);
  const double hx = 0.5 * obstacle.length;
  const double hy = 0.5 * obstacle.width;
  for (const auto& point : std::vector<std::pair<double, double>>{
           {-hx, -hy}, {hx, -hy}, {hx, hy}, {-hx, hy}}) {
    vertices.push_back({obstacle.x + c * point.first - s * point.second,
                        obstacle.y + s * point.first + c * point.second});
  }
  return vertices;
}

std::string Stamp() {
  const auto now = std::chrono::system_clock::now();
  const auto milliseconds =
      std::chrono::duration_cast<std::chrono::milliseconds>(
          now.time_since_epoch()) % 1000;
  const std::time_t value = std::chrono::system_clock::to_time_t(now);
  std::tm local{};
  localtime_r(&value, &local);
  std::ostringstream stream;
  stream << std::put_time(&local, "%Y%m%d_%H%M%S") << '_'
         << std::setw(3) << std::setfill('0') << milliseconds.count();
  return stream.str();
}

struct PlanningResult {
  scene::SceneSnapshot scene;
  std::string planner;
  std::string pair_id;
  Json request;
  Json response;
  be::ProcessedPath path;
  std::vector<be::ReferenceTrajectoryPoint> trajectory;
  double timing_seconds = 0.0;
  bool success = false;
  std::string error;
  std::string result_directory;
};

class PlanningNode {
 public:
  PlanningNode() : private_("~") {}
  ~PlanningNode() {
    if (worker_.joinable()) worker_.join();
  }

  bool Initialize() {
    if (!scenario_.Load(private_) || !LoadConfiguration()) return false;
    command_ = private_.serviceClient<brs_experiment::SetObjectPose>(
        "/simulation/set_object_pose");
    if (!command_.waitForExistence(ros::Duration(10.0))) {
      ROS_ERROR("Simulation service unavailable");
      return false;
    }
    visualizer_.Initialize(private_, scenario_.frame_id(), vehicle_,
                          "/buffered_footprint_planner/markers");
    std::string error;
    if (!brs_playback_.Initialize(
            private_, &visualizer_, vehicle_, playback_speed_,
            playback_frequency_, swept_resolution_, history_spacing_,
            "BRS", "brs", &error) ||
        !ha_playback_.Initialize(
            private_, &visualizer_, vehicle_, playback_speed_,
            playback_frequency_, swept_resolution_, history_spacing_,
            "HA", "ha", &error)) {
      ROS_ERROR("Playback init failed: %s", error.c_str());
      return false;
    }
    brs_path_pub_ = private_.advertise<nav_msgs::Path>(
        "/search_path/brs", 1, true);
    ha_path_pub_ = private_.advertise<nav_msgs::Path>(
        "/search_path/ha", 1, true);
    brs_trajectory_pub_ = private_.advertise<brs_experiment::Trajectory>(
        "/reference_trajectory/brs", 1, true);
    ha_trajectory_pub_ = private_.advertise<brs_experiment::Trajectory>(
        "/reference_trajectory/ha", 1, true);
    lock_sub_ = private_.subscribe(
        "/simulation/start_locked", 1, &PlanningNode::LockCallback, this);
    revision_sub_ = private_.subscribe(
        "/simulation/scene_revision", 1,
        &PlanningNode::RevisionCallback, this);
    completion_timer_ = private_.createTimer(
        ros::Duration(0.02), &PlanningNode::CompletionTimer, this);
    ROS_INFO("Planning node ready: BOTH uses one snapshot/request for BRS and HA");
    return true;
  }

 private:
  bool LoadConfiguration() {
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
    private_.param("planning/sample_spacing", sample_spacing_, 0.01);
    private_.param("planning/safety_margin", safety_margin_, 0.02);
    private_.param("planning/collision_step", collision_step_, 0.005);
    private_.param("planning/terminal_reverse_distance", terminal_reverse_,
                   0.20);
    private_.param("planning/time_limit", time_limit_, 10.0);
    private_.param("processing/motion_epsilon", motion_epsilon_, 0.0001);
    private_.param("processing/short_segment_threshold", short_threshold_,
                   0.01);
    private_.param("timing/max_forward_speed", timing_.max_forward_speed,
                   0.25);
    private_.param("timing/max_reverse_speed", timing_.max_reverse_speed,
                   0.25);
    private_.param("timing/max_acceleration", timing_.max_acceleration, 0.10);
    private_.param("timing/max_deceleration", timing_.max_deceleration, 0.10);
    timing_.motion_epsilon = motion_epsilon_;
    private_.param("vehicle/max_steering_angle", max_steering_, 0.3491);
    private_.param("results_directory", results_root_, std::string());
    private_.param("visualization/playback_speed", playback_speed_, 1.0);
    private_.param("visualization/playback_frequency_hz", playback_frequency_,
                   100.0);
    private_.param("visualization/swept_area_resolution", swept_resolution_,
                   0.005);
    private_.param("visualization/body_history_spacing", history_spacing_,
                   0.005);
    return !results_root_.empty();
  }

  bool Command(std::uint8_t action, const std::string& id,
               brs_experiment::SetObjectPose::Response* output) {
    brs_experiment::SetObjectPose service;
    service.request.action = action;
    service.request.object_id = id;
    if (!command_.call(service)) return false;
    if (output) *output = service.response;
    return service.response.success;
  }

  bool Snapshot(scene::SceneSnapshot* output, std::string* mode,
                std::string* error) {
    brs_experiment::SetObjectPose::Response response;
    if (!Command(brs_experiment::SetObjectPoseRequest::BEGIN_PLANNING, "",
                 &response)) {
      *error = response.message.empty() ? "Cannot lock planning scene"
                                       : response.message;
      return false;
    }
    *mode = response.planner;
    if (!Command(brs_experiment::SetObjectPoseRequest::QUERY_POSE,
                 "vehicle_1", &response)) {
      *error = "Cannot query vehicle pose";
      Release();
      return false;
    }
    const scene::Pose2d start{response.x, response.y, response.yaw};
    for (const auto& obstacle : scenario_.obstacles()) {
      if (!Command(brs_experiment::SetObjectPoseRequest::QUERY_POSE,
                   obstacle.id, &response) ||
          !scenario_.SetObstaclePose(obstacle.id, response.x, response.y,
                                     response.yaw)) {
        *error = "Cannot query obstacle " + obstacle.id;
        Release();
        return false;
      }
    }
    *output = scenario_.Snapshot(start);
    return true;
  }

  void Release() {
    brs_experiment::SetObjectPose::Response response;
    Command(brs_experiment::SetObjectPoseRequest::END_PLANNING, "", &response);
  }

  Json Request(const scene::SceneSnapshot& snapshot) const {
    Json obstacles = Json::array();
    for (const auto& obstacle : snapshot.obstacles)
      obstacles.push_back(Polygon(obstacle));
    return {
        {"schema_version", 1},
        {"frame_id", snapshot.frame_id},
        {"workspace", {{snapshot.bounds[0], snapshot.bounds[2]},
                       {snapshot.bounds[1], snapshot.bounds[2]},
                       {snapshot.bounds[1], snapshot.bounds[3]},
                       {snapshot.bounds[0], snapshot.bounds[3]}}},
        {"obstacles", obstacles},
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

  std::vector<std::string> Planners(const std::string& mode) const {
    if (mode == "BOTH") return {"BRS", "HA"};
    return {mode};
  }

  PlanningResult Plan(const scene::SceneSnapshot& snapshot,
                      const Json& request, const std::string& planner,
                      const std::string& pair_id) const {
    PlanningResult result;
    result.scene = snapshot;
    result.request = request;
    result.planner = planner;
    result.pair_id = pair_id;
    try {
      result.response = pocket_planner::plan(request, planner);
    } catch (const std::exception& exception) {
      result.response = {{"success", false}, {"status", "exception"},
                         {"message", exception.what()},
                         {"planning_time", 0.0}};
    }
    result.success = result.response.value("success", false);
    if (result.success) {
      result.success = be::ProcessPlannerPath(
          result.response, motion_epsilon_, short_threshold_, &result.path,
          &result.error);
    }
    if (result.success) {
      const auto begin = std::chrono::steady_clock::now();
      result.success = be::ParameterizeByArcLength(
          result.path, timing_, &result.trajectory, &result.error);
      result.timing_seconds = std::chrono::duration<double>(
          std::chrono::steady_clock::now() - begin).count();
    }
    if (!result.success && result.error.empty()) {
      result.error = result.response.value(
          "message", result.response.value(
              "status", std::string("planning failed")));
    }
    Save(&result);
    return result;
  }

  void LockCallback(const std_msgs::Bool::ConstPtr& message) {
    const bool rising = message->data && !last_locked_;
    last_locked_ = message->data;
    if (!rising || planning_.exchange(true)) return;
    if (worker_.joinable()) worker_.join();
    scene::SceneSnapshot snapshot;
    std::string mode;
    std::string error;
    if (!Snapshot(&snapshot, &mode, &error)) {
      planning_ = false;
      ROS_ERROR("%s", error.c_str());
      return;
    }
    brs_playback_.StopAndClear();
    ha_playback_.StopAndClear();
    visualizer_.ClearPlanningResults();
    visualizer_.QueuePlanningStage(
        snapshot.bounds, mode == "BOTH" ? "Planning: BRS + HA"
                                        : "Planning: " + mode);
    visualizer_.Trigger();
    const Json request = Request(snapshot);  // One immutable common request.
    const std::string pair_id = Stamp() + "_scene_" +
                                std::to_string(snapshot.task_id);
    worker_ = std::thread([this, snapshot, mode, request, pair_id]() {
      auto results = std::make_shared<std::vector<PlanningResult>>();
      for (const auto& planner : Planners(mode)) {
        // Deliberately sequential: both receive exactly the same snapshot and
        // JSON request, and either failure cannot prevent the other call.
        results->push_back(Plan(snapshot, request, planner, pair_id));
      }
      std::lock_guard<std::mutex> lock(mutex_);
      completed_ = results;
    });
  }

  void RevisionCallback(const std_msgs::UInt64::ConstPtr& message) {
    if (!have_revision_) {
      revision_ = message->data;
      have_revision_ = true;
      return;
    }
    if (message->data == revision_) return;
    revision_ = message->data;
    if (planning_) return;
    brs_playback_.StopAndClear();
    ha_playback_.StopAndClear();
    visualizer_.ClearPlanningResults();
    visualizer_.Trigger();
    PublishEmpty(brs_path_pub_);
    PublishEmpty(ha_path_pub_);
  }

  void CompletionTimer(const ros::TimerEvent&) {
    std::shared_ptr<std::vector<PlanningResult>> results;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      results.swap(completed_);
    }
    if (!results) return;
    const ros::Time shared_start = ros::Time::now();
    bool any_success = false;
    for (const auto& result : *results) {
      if (result.success) {
        Publish(result, shared_start);
        any_success = true;
      } else {
        ROS_ERROR("%s planning failed: %s", result.planner.c_str(),
                  result.error.c_str());
      }
    }
    visualizer_.ClearPlanningStage();
    if (!any_success && !results->empty()) {
      visualizer_.QueuePlanningStage(results->front().scene.bounds,
                                     "BRS and HA failed");
    }
    visualizer_.Trigger();
    Release();
    planning_ = false;
  }

  void PublishEmpty(ros::Publisher& publisher) const {
    nav_msgs::Path empty;
    empty.header.frame_id = scenario_.frame_id();
    empty.header.stamp = ros::Time::now();
    publisher.publish(empty);
  }

  void Publish(const PlanningResult& result,
               const ros::Time& shared_start) {
    nav_msgs::Path path;
    path.header.frame_id = result.scene.frame_id;
    path.header.stamp = shared_start;
    for (const auto& point : result.path.points) {
      geometry_msgs::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = point.x;
      pose.pose.position.y = point.y;
      pose.pose.orientation = Quaternion(point.yaw);
      path.poses.push_back(pose);
    }
    brs_experiment::Trajectory trajectory;
    trajectory.header = path.header;
    trajectory.task_id = result.scene.task_id;
    trajectory.planner = result.planner;
    trajectory.result_directory = result.result_directory;
    for (const auto& point : result.trajectory) {
      brs_experiment::TrajectoryPoint output;
      output.time = point.time;
      output.x = point.x;
      output.y = point.y;
      output.yaw = point.yaw;
      output.velocity = point.velocity;
      output.acceleration = point.acceleration;
      output.gear = point.gear;
      trajectory.points.push_back(output);
    }
    const auto visual = be::ToVisualizationTrajectory(
        result.trajectory, result.path.points, vehicle_);
    std::string error;
    if (result.planner == "BRS") {
      brs_path_pub_.publish(path);
      brs_trajectory_pub_.publish(trajectory);
      if (!brs_playback_.Start(visual, shared_start, &error))
        ROS_ERROR("BRS playback failed: %s", error.c_str());
    } else {
      ha_path_pub_.publish(path);
      ha_trajectory_pub_.publish(trajectory);
      if (!ha_playback_.Start(visual, shared_start, &error))
        ROS_ERROR("HA playback failed: %s", error.c_str());
    }
    ROS_INFO("%s succeeded: %.3f m, %d -> %d changes, %.3f s; %s",
             result.planner.c_str(), result.path.length,
             result.path.original_gear_changes, result.path.gear_changes,
             result.trajectory.back().time,
             result.result_directory.c_str());
  }

  void Save(PlanningResult* result) const {
    try {
      const fs::path base = fs::path(results_root_) / "simulation" /
                            result->planner;
      fs::create_directories(base);
      std::ostringstream name;
      name << result->pair_id << "_task_" << std::setw(3)
           << std::setfill('0') << result->scene.task_id;
      fs::path directory = base / name.str();
      int suffix = 1;
      while (fs::exists(directory))
        directory = base / (name.str() + "_" + std::to_string(suffix++));
      fs::create_directories(directory);
      result->result_directory = directory.string();

      be::Scene scene;
      scene.task_id = result->scene.task_id;
      scene.frame_id = result->scene.frame_id;
      scene.bounds = result->scene.bounds;
      scene.start = {result->scene.start.x, result->scene.start.y,
                     result->scene.start.yaw};
      scene.goal = {result->scene.goal.x, result->scene.goal.y,
                    result->scene.goal.yaw};
      for (const auto& obstacle : result->scene.obstacles) {
        scene.obstacles.push_back({obstacle.id, obstacle.x, obstacle.y,
                                   obstacle.yaw, obstacle.length,
                                   obstacle.width});
      }
      std::string scene_error;
      be::SaveScene((directory / "scene.yaml").string(), scene, &scene_error);
      std::ofstream(directory / "request.json")
          << std::setw(2) << result->request << '\n';
      std::ofstream(directory / "raw_planner_response.json")
          << std::setw(2) << result->response << '\n';
      std::ofstream path(directory / "processed_path.csv");
      path << "s,x,y,yaw,kappa,direction\n" << std::setprecision(17);
      for (const auto& point : result->path.points)
        path << point.s << ',' << point.x << ',' << point.y << ','
             << point.yaw << ',' << point.kappa << ',' << point.direction
             << '\n';
      std::ofstream trajectory(directory / "reference_trajectory.csv");
      trajectory << "time,x,y,yaw,velocity,acceleration,gear\n"
                 << std::setprecision(17);
      for (const auto& point : result->trajectory)
        trajectory << point.time << ',' << point.x << ',' << point.y << ','
                   << point.yaw << ',' << point.velocity << ','
                   << point.acceleration << ',' << point.gear << '\n';
      std::ofstream events(directory / "path_events.csv");
      events << "s,x,y,yaw,direction_before,direction_after,kappa_before,"
                "kappa_after,type,retained,note\n"
             << std::setprecision(17);
      for (const auto& event : result->path.events)
        events << event.s << ',' << event.x << ',' << event.y << ','
               << event.yaw << ',' << event.before << ',' << event.after
               << ',' << event.kappa_before << ',' << event.kappa_after
               << ',' << event.type << ',' << (event.retained ? 1 : 0)
               << ',' << '"' << event.note << '"' << '\n';
      const Json summary = {
          {"pair_id", result->pair_id},
          {"task_id", result->scene.task_id},
          {"planner", result->planner},
          {"success", result->success},
          {"failure_reason", result->success ? "" : result->error},
          {"search_planning_time",
           result->response.value("planning_time", 0.0)},
          {"time_parameterization_time", result->timing_seconds},
          {"path_length", result->path.length},
          {"forward_path_length", result->path.forward_length},
          {"reverse_path_length", result->path.reverse_length},
          {"original_gear_changes", result->path.original_gear_changes},
          {"processed_gear_changes", result->path.gear_changes},
          {"curvature_jumps", result->path.curvature_jumps},
          {"short_segments_retained", result->path.short_segments},
          {"trajectory_total_time",
           result->trajectory.empty() ? 0.0
                                      : result->trajectory.back().time}};
      std::ofstream(directory / "summary.json")
          << std::setw(2) << summary << '\n';
    } catch (const std::exception& exception) {
      ROS_ERROR("Result save failed: %s", exception.what());
    }
  }

  ros::NodeHandle private_;
  ScenarioManager scenario_;
  VehicleParameter vehicle_;
  visualization::SceneVisualizer visualizer_;
  visualization::TrajectoryPlaybackVisualizer brs_playback_;
  visualization::TrajectoryPlaybackVisualizer ha_playback_;
  ros::ServiceClient command_;
  ros::Subscriber lock_sub_;
  ros::Subscriber revision_sub_;
  ros::Publisher brs_path_pub_;
  ros::Publisher ha_path_pub_;
  ros::Publisher brs_trajectory_pub_;
  ros::Publisher ha_trajectory_pub_;
  ros::Timer completion_timer_;
  std::thread worker_;
  std::atomic<bool> planning_{false};
  std::mutex mutex_;
  std::shared_ptr<std::vector<PlanningResult>> completed_;
  bool last_locked_ = false;
  bool have_revision_ = false;
  std::uint64_t revision_ = 0;
  be::TimingParameters timing_;
  double sample_spacing_ = 0.01;
  double safety_margin_ = 0.02;
  double collision_step_ = 0.005;
  double terminal_reverse_ = 0.20;
  double time_limit_ = 10.0;
  double motion_epsilon_ = 0.0001;
  double short_threshold_ = 0.01;
  double max_steering_ = 0.3491;
  double playback_speed_ = 1.0;
  double playback_frequency_ = 100.0;
  double swept_resolution_ = 0.005;
  double history_spacing_ = 0.005;
  std::string results_root_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "brs_experiment_planning");
  PlanningNode node;
  if (!node.Initialize()) return 1;
  ros::spin();
  return 0;
}
