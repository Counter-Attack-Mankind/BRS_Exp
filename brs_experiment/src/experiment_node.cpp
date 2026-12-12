#include <ros/ros.h>
#include <pocket_planner/planner.hpp>
#include <nlohmann/json.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <sstream>
#include <string>
#include <vector>

#include "brs_experiment/path_processing.hpp"
#include "brs_experiment/scene_io.hpp"
#include "brs_experiment/time_parameterization.hpp"

namespace fs = std::filesystem;
namespace be = brs_experiment;
using Json = nlohmann::json;

namespace {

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

Json Polygon(const be::Obstacle& obstacle) {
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

struct RunResult {
  std::string planner;
  std::string pair_id;
  Json response;
  be::ProcessedPath path;
  std::vector<be::ReferenceTrajectoryPoint> trajectory;
  double timing_seconds = 0.0;
  bool success = false;
  std::string error;
  std::string result_directory;
};

class ExperimentNode {
 public:
  ExperimentNode() : private_("~") {}

  bool Initialize() {
    private_.param("planner", planner_mode_, std::string("BOTH"));
    std::transform(planner_mode_.begin(), planner_mode_.end(),
                   planner_mode_.begin(), ::toupper);
    if (planner_mode_ != "BOTH" && planner_mode_ != "BRS" &&
        planner_mode_ != "HA") {
      ROS_ERROR("planner must be BOTH, BRS or HA");
      return false;
    }
    private_.param("scene_file", scene_path_, std::string());
    private_.param("results_root", results_root_, std::string());
    if (scene_path_.empty() || results_root_.empty()) {
      ROS_ERROR("scene_file and results_root parameters are required");
      return false;
    }
    LoadParameters();
    const auto files = FindScenes(scene_path_);
    if (files.empty()) {
      ROS_ERROR("No scene YAML found at %s", scene_path_.c_str());
      return false;
    }
    const std::string batch_id = Stamp();
    InitializeBatchSummary(batch_id);
    int successful_runs = 0;
    int total_runs = 0;
    for (std::size_t index = 0; index < files.size(); ++index) {
      be::Scene scene;
      std::string error;
      if (!be::LoadScene(files[index], &scene, &error)) {
        ROS_ERROR("%s", error.c_str());
        continue;
      }
      const Json request = Request(scene);  // Shared by the paired runs.
      std::ostringstream pair;
      pair << batch_id << "_scene_" << std::setw(3) << std::setfill('0')
           << index << "_task_" << scene.task_id;
      for (const auto& planner : Planners()) {
        ++total_runs;
        RunResult result = Run(scene, request, planner, pair.str());
        if (result.success) ++successful_runs;
        AppendBatchSummary(files[index], scene.task_id, result);
      }
    }
    ROS_INFO("%s batch: %d/%d algorithm runs succeeded; summary %s",
             planner_mode_.c_str(), successful_runs, total_runs,
             batch_summary_.c_str());
    // A failed algorithm is an experimental outcome, not a node failure.
    return true;
  }

 private:
  void LoadParameters() {
    private_.param("planning/sample_spacing", sample_spacing_, 0.01);
    private_.param("planning/safety_margin", safety_margin_, 0.020);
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
    private_.param("vehicle/wheelbase", wheelbase_, 0.143);
    private_.param("vehicle/front_overhang", front_overhang_, 0.036);
    private_.param("vehicle/rear_overhang", rear_overhang_, 0.032);
    private_.param("vehicle/width", vehicle_width_, 0.191);
    private_.param("vehicle/max_steering_angle", max_steering_, 0.3491);
  }

  std::vector<std::string> Planners() const {
    return planner_mode_ == "BOTH"
               ? std::vector<std::string>{"BRS", "HA"}
               : std::vector<std::string>{planner_mode_};
  }

  std::vector<std::string> FindScenes(const std::string& input) const {
    std::vector<std::string> files;
    const fs::path path(input);
    if (fs::is_regular_file(path)) {
      files.push_back(path.string());
    } else if (fs::is_directory(path)) {
      for (const auto& entry : fs::recursive_directory_iterator(path)) {
        if (entry.is_regular_file() &&
            (entry.path().extension() == ".yaml" ||
             entry.path().extension() == ".yml")) {
          files.push_back(entry.path().string());
        }
      }
    }
    std::sort(files.begin(), files.end());
    return files;
  }

  Json Request(const be::Scene& scene) const {
    Json obstacles = Json::array();
    for (const auto& obstacle : scene.obstacles)
      obstacles.push_back(Polygon(obstacle));
    return {
        {"schema_version", 1},
        {"frame_id", scene.frame_id},
        {"workspace", {{scene.bounds[0], scene.bounds[2]},
                       {scene.bounds[1], scene.bounds[2]},
                       {scene.bounds[1], scene.bounds[3]},
                       {scene.bounds[0], scene.bounds[3]}}},
        {"obstacles", obstacles},
        {"start", {scene.start.x, scene.start.y, scene.start.yaw}},
        {"goal", {scene.goal.x, scene.goal.y, scene.goal.yaw}},
        {"vehicle", {{"wheelbase", wheelbase_},
                     {"front_from_rear_axle", wheelbase_ + front_overhang_},
                     {"rear_from_rear_axle", rear_overhang_},
                     {"width", vehicle_width_},
                     {"max_steering_angle", max_steering_}}},
        {"planning", {{"sample_spacing", sample_spacing_},
                      {"safety_margin", safety_margin_},
                      {"collision_step", collision_step_},
                      {"terminal_reverse_distance", terminal_reverse_},
                      {"time_limit", time_limit_}}}};
  }

  RunResult Run(const be::Scene& scene, const Json& request,
                const std::string& planner,
                const std::string& pair_id) const {
    RunResult result;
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
    const fs::path directory = UniqueResultDirectory(
        planner, pair_id, scene.task_id);
    result.result_directory = directory.string();
    SaveResults(directory, scene, request, result);
    if (result.success) {
      ROS_INFO("%s pair %s: %.3f m, %d -> %d changes, %.3f s",
               planner.c_str(), pair_id.c_str(), result.path.length,
               result.path.original_gear_changes, result.path.gear_changes,
               result.trajectory.back().time);
    } else {
      ROS_WARN("%s pair %s failed: %s", planner.c_str(), pair_id.c_str(),
               result.error.c_str());
    }
    return result;
  }

  fs::path UniqueResultDirectory(const std::string& planner,
                                 const std::string& pair_id,
                                 int task_id) const {
    const fs::path base = fs::path(results_root_) / "experiment" / planner;
    fs::create_directories(base);
    std::ostringstream name;
    name << pair_id << "_task_" << std::setw(3) << std::setfill('0')
         << task_id;
    fs::path candidate = base / name.str();
    int suffix = 1;
    while (fs::exists(candidate))
      candidate = base / (name.str() + "_" + std::to_string(suffix++));
    fs::create_directories(candidate);
    return candidate;
  }

  void InitializeBatchSummary(const std::string& batch_id) {
    const fs::path base = fs::path(results_root_) / "experiment";
    fs::create_directories(base);
    batch_summary_ = (base / ("batch_" + batch_id + ".csv")).string();
    std::ofstream output(batch_summary_);
    output << "pair_id,scene_file,task_id,planner,success,"
              "search_planning_time,time_parameterization_time,path_length,"
              "forward_path_length,reverse_path_length,original_gear_changes,"
              "processed_gear_changes,curvature_jumps,trajectory_total_time,"
              "failure_reason,result_directory\n";
  }

  void AppendBatchSummary(const std::string& scene_file, int task_id,
                          const RunResult& result) const {
    std::ofstream output(batch_summary_, std::ios::app);
    output << result.pair_id << ',' << '"' << scene_file << '"' << ','
           << task_id << ',' << result.planner << ','
           << (result.success ? 1 : 0) << ','
           << result.response.value("planning_time", 0.0) << ','
           << result.timing_seconds << ',' << result.path.length << ','
           << result.path.forward_length << ',' << result.path.reverse_length
           << ',' << result.path.original_gear_changes << ','
           << result.path.gear_changes << ',' << result.path.curvature_jumps
           << ',' << (result.trajectory.empty()
                           ? 0.0 : result.trajectory.back().time)
           << ',' << '"' << result.error << '"' << ',' << '"'
           << result.result_directory << '"' << '\n';
  }

  bool SaveResults(const fs::path& directory, const be::Scene& scene,
                   const Json& request, const RunResult& result) const {
    try {
      std::string error;
      if (!be::SaveScene((directory / "scene.yaml").string(), scene, &error))
        throw std::runtime_error(error);
      std::ofstream(directory / "request.json")
          << std::setw(2) << request << '\n';
      std::ofstream(directory / "raw_planner_response.json")
          << std::setw(2) << result.response << '\n';
      std::ofstream path(directory / "processed_path.csv");
      path << "s,x,y,yaw,kappa,direction\n" << std::setprecision(17);
      for (const auto& point : result.path.points)
        path << point.s << ',' << point.x << ',' << point.y << ','
             << point.yaw << ',' << point.kappa << ',' << point.direction
             << '\n';
      std::ofstream trajectory(directory / "reference_trajectory.csv");
      trajectory << "time,x,y,yaw,velocity,acceleration,gear\n"
                 << std::setprecision(17);
      for (const auto& point : result.trajectory)
        trajectory << point.time << ',' << point.x << ',' << point.y << ','
                   << point.yaw << ',' << point.velocity << ','
                   << point.acceleration << ',' << point.gear << '\n';
      std::ofstream events(directory / "path_events.csv");
      events << "s,x,y,yaw,direction_before,direction_after,kappa_before,"
                "kappa_after,type,retained,note\n"
             << std::setprecision(17);
      for (const auto& event : result.path.events)
        events << event.s << ',' << event.x << ',' << event.y << ','
               << event.yaw << ',' << event.before << ',' << event.after
               << ',' << event.kappa_before << ',' << event.kappa_after
               << ',' << event.type << ',' << (event.retained ? 1 : 0)
               << ',' << '"' << event.note << '"' << '\n';
      const Json summary = {
          {"pair_id", result.pair_id}, {"task_id", scene.task_id},
          {"planner", result.planner}, {"success", result.success},
          {"failure_reason", result.success ? "" : result.error},
          {"search_planning_time",
           result.response.value("planning_time", 0.0)},
          {"time_parameterization_time", result.timing_seconds},
          {"path_length", result.path.length},
          {"forward_path_length", result.path.forward_length},
          {"reverse_path_length", result.path.reverse_length},
          {"original_gear_changes", result.path.original_gear_changes},
          {"processed_gear_changes", result.path.gear_changes},
          {"curvature_jumps", result.path.curvature_jumps},
          {"short_segments_retained", result.path.short_segments},
          {"trajectory_total_time", result.trajectory.empty()
                                        ? 0.0
                                        : result.trajectory.back().time}};
      std::ofstream(directory / "summary.json")
          << std::setw(2) << summary << '\n';
      return true;
    } catch (const std::exception& exception) {
      ROS_ERROR("Result save error: %s", exception.what());
      return false;
    }
  }

  ros::NodeHandle private_;
  std::string planner_mode_;
  std::string scene_path_;
  std::string results_root_;
  std::string batch_summary_;
  double sample_spacing_ = 0.01;
  double safety_margin_ = 0.02;
  double collision_step_ = 0.005;
  double terminal_reverse_ = 0.20;
  double time_limit_ = 10.0;
  double motion_epsilon_ = 0.0001;
  double short_threshold_ = 0.01;
  double wheelbase_ = 0.143;
  double front_overhang_ = 0.036;
  double rear_overhang_ = 0.032;
  double vehicle_width_ = 0.191;
  double max_steering_ = 0.3491;
  be::TimingParameters timing_;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "brs_batch_experiment");
  ExperimentNode node;
  return node.Initialize() ? 0 : 1;
}
