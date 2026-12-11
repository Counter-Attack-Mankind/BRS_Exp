#include <ros/ros.h>
#include <nav_msgs/Path.h>
#include <geometry_msgs/PoseStamped.h>
#include <visualization_msgs/MarkerArray.h>
#include <brs_experiment_msgs/Trajectory.h>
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
geometry_msgs::Quaternion Quaternion(double yaw) {
  geometry_msgs::Quaternion q; q.z = std::sin(0.5 * yaw); q.w = std::cos(0.5 * yaw); return q;
}

Json Polygon(const be::Obstacle& o) {
  Json vertices = Json::array();
  const double c = std::cos(o.yaw), s = std::sin(o.yaw);
  const double hx = 0.5 * o.length, hy = 0.5 * o.width;
  for (const auto& p : std::vector<std::pair<double,double>>{{-hx,-hy},{hx,-hy},{hx,hy},{-hx,hy}})
    vertices.push_back({o.x + c*p.first - s*p.second, o.y + s*p.first + c*p.second});
  return vertices;
}

std::string Stamp() {
  const auto now = std::chrono::system_clock::now();
  const auto ms = std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch()) % 1000;
  const std::time_t value = std::chrono::system_clock::to_time_t(now);
  std::tm tm{}; localtime_r(&value, &tm);
  std::ostringstream out; out << std::put_time(&tm, "%Y%m%d_%H%M%S") << '_'
                              << std::setw(3) << std::setfill('0') << ms.count();
  return out.str();
}

class ExperimentNode {
 public:
  ExperimentNode() : private_("~") {
    path_pub_ = node_.advertise<nav_msgs::Path>("search_path", 1, true);
    trajectory_pub_ = node_.advertise<brs_experiment_msgs::Trajectory>("reference_trajectory", 1, true);
    markers_pub_ = node_.advertise<visualization_msgs::MarkerArray>("markers", 1, true);
    vehicle_pub_ = node_.advertise<visualization_msgs::Marker>("playback_vehicle", 1, true);
  }

  bool Initialize() {
    private_.param("planner", planner_, std::string("BRS"));
    std::transform(planner_.begin(), planner_.end(), planner_.begin(), ::toupper);
    if (planner_ != "BRS" && planner_ != "HA") { ROS_ERROR("planner must be BRS or HA"); return false; }
    private_.param("mode", mode_, std::string("simulation"));
    private_.param("scene_file", scene_path_, std::string());
    private_.param("results_root", results_root_, std::string());
    private_.param("playback_speed", playback_speed_, 1.0);
    private_.param("stay_alive", stay_alive_, mode_ == "simulation");
    if (scene_path_.empty() || results_root_.empty()) {
      ROS_ERROR("scene_file and results_root parameters are required"); return false;
    }
    LoadParameters();
    if (mode_ == "experiment") InitializeBatchSummary();
    const std::vector<std::string> files = FindScenes(scene_path_);
    if (files.empty()) { ROS_ERROR("No scene YAML found at %s", scene_path_.c_str()); return false; }
    int succeeded = 0;
    for (const auto& file : files) if (Run(file)) ++succeeded;
    ROS_INFO("%s: %d/%zu planning runs succeeded", planner_.c_str(), succeeded, files.size());
    if (!last_trajectory_.empty() && mode_ == "simulation") {
      playback_start_ = ros::Time::now();
      playback_timer_ = node_.createTimer(ros::Duration(0.02), &ExperimentNode::Playback, this);
    }
    return succeeded == static_cast<int>(files.size()) || mode_ == "experiment";
  }

  bool stay_alive() const { return stay_alive_; }

 private:
  void LoadParameters() {
    private_.param("planning/sample_spacing", sample_spacing_, 0.01);
    private_.param("planning/safety_margin", safety_margin_, 0.020);
    private_.param("planning/collision_step", collision_step_, 0.005);
    private_.param("planning/terminal_reverse_distance", terminal_reverse_distance_, 0.20);
    private_.param("planning/time_limit", time_limit_, 10.0);
    private_.param("processing/motion_epsilon", motion_epsilon_, 0.0001);
    private_.param("processing/short_segment_threshold", short_segment_threshold_, 0.01);
    private_.param("timing/max_forward_speed", timing_.max_forward_speed, 0.25);
    private_.param("timing/max_reverse_speed", timing_.max_reverse_speed, 0.20);
    private_.param("timing/max_acceleration", timing_.max_acceleration, 0.10);
    private_.param("timing/max_deceleration", timing_.max_deceleration, 0.10);
    timing_.motion_epsilon = motion_epsilon_;
    private_.param("vehicle/wheelbase", wheelbase_, 0.143);
    private_.param("vehicle/front_overhang", front_overhang_, 0.036);
    private_.param("vehicle/rear_overhang", rear_overhang_, 0.032);
    private_.param("vehicle/width", vehicle_width_, 0.191);
    private_.param("vehicle/max_steering_angle", max_steering_angle_, 0.3491);
  }

  std::vector<std::string> FindScenes(const std::string& input) const {
    std::vector<std::string> files; const fs::path path(input);
    if (fs::is_regular_file(path)) files.push_back(path.string());
    else if (fs::is_directory(path)) {
      for (const auto& entry : fs::recursive_directory_iterator(path))
        if (entry.is_regular_file() && (entry.path().extension() == ".yaml" || entry.path().extension() == ".yml"))
          files.push_back(entry.path().string());
    }
    std::sort(files.begin(), files.end()); return files;
  }

  Json Request(const be::Scene& scene) const {
    Json obstacles = Json::array(); for (const auto& o : scene.obstacles) obstacles.push_back(Polygon(o));
    return {{"schema_version",1},{"frame_id",scene.frame_id},
      {"workspace",{{scene.bounds[0],scene.bounds[2]},{scene.bounds[1],scene.bounds[2]},
                     {scene.bounds[1],scene.bounds[3]},{scene.bounds[0],scene.bounds[3]}}},
      {"obstacles",obstacles},{"start",{scene.start.x,scene.start.y,scene.start.yaw}},
      {"goal",{scene.goal.x,scene.goal.y,scene.goal.yaw}},
      {"vehicle",{{"wheelbase",wheelbase_},{"front_from_rear_axle",wheelbase_+front_overhang_},
                   {"rear_from_rear_axle",rear_overhang_},{"width",vehicle_width_},
                   {"max_steering_angle",max_steering_angle_}}},
      {"planning",{{"sample_spacing",sample_spacing_},{"safety_margin",safety_margin_},
                    {"collision_step",collision_step_},{"terminal_reverse_distance",terminal_reverse_distance_},
                    {"time_limit",time_limit_}}}};
  }

  bool Run(const std::string& scene_file) {
    be::Scene scene; std::string error;
    if (!be::LoadScene(scene_file, &scene, &error)) { ROS_ERROR("%s", error.c_str()); return false; }
    const Json request = Request(scene);
    Json response;
    try { response = pocket_planner::plan(request, planner_); }
    catch (const std::exception& e) {
      response = {{"success",false},{"status","exception"},{"message",e.what()},
                  {"method",planner_},{"planning_time",0.0}};
    }
    be::ProcessedPath path; std::vector<be::TrajectoryPoint> trajectory;
    double timing_seconds = 0.0;
    bool success = response.value("success", false);
    if (success) success = be::ProcessPlannerPath(response, motion_epsilon_, short_segment_threshold_, &path, &error);
    if (success) {
      const auto begin = std::chrono::steady_clock::now();
      success = be::ParameterizeByArcLength(path, timing_, &trajectory, &error);
      timing_seconds = std::chrono::duration<double>(std::chrono::steady_clock::now() - begin).count();
    }
    if (!success && error.empty()) error = response.value("message", response.value("status", "planning failed"));
    const fs::path directory = UniqueResultDirectory(scene.task_id);
    if (!SaveResults(directory, scene, request, response, path, trajectory, timing_seconds, success, error))
      ROS_ERROR("Could not save complete result in %s", directory.string().c_str());
    AppendBatchSummary(scene_file, scene.task_id, response, path, trajectory,
                       timing_seconds, success, error, directory.string());
    if (!success) { ROS_WARN("%s failed: %s", scene_file.c_str(), error.c_str()); return false; }
    Publish(scene, path, trajectory, directory.string());
    last_scene_ = scene; last_trajectory_ = trajectory;
    ROS_INFO("%s task %d: length %.3f m, changes %d, duration %.3f s, saved %s",
             planner_.c_str(), scene.task_id, path.length, path.gear_changes,
             trajectory.back().time, directory.string().c_str());
    return true;
  }

  fs::path UniqueResultDirectory(int task_id) const {
    const fs::path base = fs::path(results_root_) / mode_ / planner_;
    fs::create_directories(base);
    std::ostringstream name; name << Stamp() << "_task_" << std::setw(3) << std::setfill('0') << task_id;
    fs::path candidate = base / name.str(); int suffix = 1;
    while (fs::exists(candidate)) candidate = base / (name.str() + "_" + std::to_string(suffix++));
    fs::create_directories(candidate); return candidate;
  }

  void InitializeBatchSummary() {
    const fs::path base = fs::path(results_root_) / "experiment" / planner_;
    fs::create_directories(base);
    batch_summary_ = (base / ("batch_" + Stamp() + ".csv")).string();
    std::ofstream out(batch_summary_);
    out << "scene_file,task_id,planner,success,search_planning_time,time_parameterization_time,"
           "path_length,gear_changes,curvature_jumps,trajectory_total_time,failure_reason,result_directory\n";
  }

  void AppendBatchSummary(const std::string& scene_file, int task_id,
                          const Json& response, const be::ProcessedPath& path,
                          const std::vector<be::TrajectoryPoint>& trajectory,
                          double timing_seconds, bool success,
                          const std::string& error, const std::string& result_dir) const {
    if (batch_summary_.empty()) return;
    std::ofstream out(batch_summary_, std::ios::app);
    out << '"' << scene_file << '"' << ',' << task_id << ',' << planner_ << ',' << (success?1:0)
        << ',' << response.value("planning_time",0.0) << ',' << timing_seconds << ',' << path.length
        << ',' << path.gear_changes << ',' << path.curvature_jumps << ','
        << (trajectory.empty()?0.0:trajectory.back().time) << ',' << '"' << error << '"'
        << ',' << '"' << result_dir << '"' << '\n';
  }

  bool SaveResults(const fs::path& dir, const be::Scene& scene, const Json& request,
                   const Json& response, const be::ProcessedPath& path,
                   const std::vector<be::TrajectoryPoint>& trajectory,
                   double timing_seconds, bool success, const std::string& error) const {
    try {
      std::string scene_error; if (!be::SaveScene((dir/"scene.yaml").string(), scene, &scene_error)) throw std::runtime_error(scene_error);
      std::ofstream(dir/"request.json") << std::setw(2) << request << '\n';
      std::ofstream(dir/"raw_planner_response.json") << std::setw(2) << response << '\n';
      std::ofstream p(dir/"processed_path.csv"); p << "s,x,y,yaw,kappa,direction\n" << std::setprecision(17);
      for (const auto& a : path.points) p << a.s<<','<<a.x<<','<<a.y<<','<<a.yaw<<','<<a.kappa<<','<<a.direction<<'\n';
      std::ofstream t(dir/"reference_trajectory.csv"); t << "time,x,y,yaw,velocity,acceleration,gear\n" << std::setprecision(17);
      for (const auto& a : trajectory) t << a.time<<','<<a.x<<','<<a.y<<','<<a.yaw<<','<<a.velocity<<','<<a.acceleration<<','<<a.gear<<'\n';
      std::ofstream e(dir/"path_events.csv"); e << "s,x,y,yaw,direction_before,direction_after,kappa_before,kappa_after,type,retained,note\n" << std::setprecision(17);
      for (const auto& a : path.events) e << a.s<<','<<a.x<<','<<a.y<<','<<a.yaw<<','<<a.before<<','<<a.after<<','<<a.kappa_before<<','<<a.kappa_after<<','<<a.type<<','<<(a.retained?1:0)<<','<<'"'<<a.note<<'"'<<'\n';
      Json summary={{"task_id",scene.task_id},{"planner",planner_},{"success",success},
        {"failure_reason",success?"":error},{"search_planning_time",response.value("planning_time",0.0)},
        {"time_parameterization_time",timing_seconds},{"path_length",path.length},
        {"gear_changes",path.gear_changes},{"curvature_jumps",path.curvature_jumps},
        {"short_segments_retained",path.short_segments},
        {"trajectory_total_time",trajectory.empty()?0.0:trajectory.back().time}};
      std::ofstream(dir/"summary.json") << std::setw(2) << summary << '\n';
      std::ofstream s(dir/"summary.csv");
      s << "task_id,planner,success,search_planning_time,time_parameterization_time,path_length,gear_changes,curvature_jumps,trajectory_total_time,failure_reason\n";
      s << scene.task_id<<','<<planner_<<','<<(success?1:0)<<','<<response.value("planning_time",0.0)<<','<<timing_seconds<<','<<path.length<<','<<path.gear_changes<<','<<path.curvature_jumps<<','<<(trajectory.empty()?0.0:trajectory.back().time)<<','<<'"'<<error<<'"'<<'\n';
      return true;
    } catch (const std::exception& e) { ROS_ERROR("Result save error: %s", e.what()); return false; }
  }

  void Publish(const be::Scene& scene, const be::ProcessedPath& path,
               const std::vector<be::TrajectoryPoint>& trajectory, const std::string& result_dir) {
    const ros::Time stamp = ros::Time::now();
    nav_msgs::Path message; message.header.frame_id=scene.frame_id; message.header.stamp=stamp;
    for (const auto& p : path.points) { geometry_msgs::PoseStamped q; q.header=message.header; q.pose.position.x=p.x; q.pose.position.y=p.y; q.pose.orientation=Quaternion(p.yaw); message.poses.push_back(q); }
    path_pub_.publish(message);
    brs_experiment_msgs::Trajectory out; out.header=message.header; out.task_id=scene.task_id; out.planner=planner_; out.result_directory=result_dir;
    for (const auto& p : trajectory) { brs_experiment_msgs::TrajectoryPoint q; q.time=p.time;q.x=p.x;q.y=p.y;q.yaw=p.yaw;q.velocity=p.velocity;q.acceleration=p.acceleration;q.gear=p.gear;out.points.push_back(q); }
    trajectory_pub_.publish(out); markers_pub_.publish(SceneMarkers(scene, path, stamp));
  }

  visualization_msgs::MarkerArray SceneMarkers(const be::Scene& scene, const be::ProcessedPath& path, const ros::Time& stamp) const {
    visualization_msgs::MarkerArray array; int id=0;
    visualization_msgs::Marker clear; clear.action=visualization_msgs::Marker::DELETEALL; array.markers.push_back(clear);
    auto line=[&](const std::vector<std::pair<double,double>>& points,const std::string& ns,float r,float g,float b){visualization_msgs::Marker m;m.header.frame_id=scene.frame_id;m.header.stamp=stamp;m.ns=ns;m.id=id++;m.type=visualization_msgs::Marker::LINE_STRIP;m.action=visualization_msgs::Marker::ADD;m.pose.orientation.w=1;m.scale.x=0.008;m.color.r=r;m.color.g=g;m.color.b=b;m.color.a=1;for(auto p:points){geometry_msgs::Point q;q.x=p.first;q.y=p.second;m.points.push_back(q);}array.markers.push_back(m);};
    line({{scene.bounds[0],scene.bounds[2]},{scene.bounds[1],scene.bounds[2]},{scene.bounds[1],scene.bounds[3]},{scene.bounds[0],scene.bounds[3]},{scene.bounds[0],scene.bounds[2]}},"workspace",.4,.4,.4);
    for(const auto&o:scene.obstacles){const auto poly=Polygon(o);std::vector<std::pair<double,double>> pts;for(const auto&q:poly)pts.push_back({q[0],q[1]});pts.push_back(pts.front());line(pts,"obstacles",.75,.12,.12);}
    for(const auto& pose_and_name:std::vector<std::pair<be::Pose2d,std::string>>{{scene.start,"START"},{scene.goal,"GOAL"}}){visualization_msgs::Marker m;m.header.frame_id=scene.frame_id;m.header.stamp=stamp;m.ns="poses";m.id=id++;m.type=visualization_msgs::Marker::ARROW;m.action=visualization_msgs::Marker::ADD;m.pose.position.x=pose_and_name.first.x;m.pose.position.y=pose_and_name.first.y;m.pose.orientation=Quaternion(pose_and_name.first.yaw);m.scale.x=.20;m.scale.y=.035;m.scale.z=.035;const bool start=pose_and_name.second=="START";m.color.r=start?.1f:.65f;m.color.g=start?.7f:.2f;m.color.b=start?.2f:.75f;m.color.a=1;array.markers.push_back(m);m.ns="pose_labels";m.id=id++;m.type=visualization_msgs::Marker::TEXT_VIEW_FACING;m.text=pose_and_name.second;m.pose.position.z=.08;m.scale.z=.07;array.markers.push_back(m);}
    for(const auto& p:path.events){visualization_msgs::Marker m;m.header.frame_id=scene.frame_id;m.header.stamp=stamp;m.ns="events";m.id=id++;m.type=visualization_msgs::Marker::SPHERE;m.action=visualization_msgs::Marker::ADD;m.pose.position.x=p.x;m.pose.position.y=p.y;m.pose.orientation.w=1;m.scale.x=m.scale.y=m.scale.z=.035;m.color.r=p.retained?1.f:.5f;m.color.g=p.retained?.55f:.5f;m.color.b=0;m.color.a=1;array.markers.push_back(m);}
    return array;
  }

  void Playback(const ros::TimerEvent&) {
    if (last_trajectory_.empty()) return;
    const double total=last_trajectory_.back().time;
    double time=(ros::Time::now()-playback_start_).toSec()*std::max(0.01,playback_speed_);
    if(time>total){playback_start_=ros::Time::now();time=0;}
    auto it=std::lower_bound(last_trajectory_.begin(),last_trajectory_.end(),time,
      [](const be::TrajectoryPoint&a,double t){return a.time<t;});
    if(it==last_trajectory_.end())it=last_trajectory_.end()-1;
    visualization_msgs::Marker m;m.header.frame_id=last_scene_.frame_id;m.header.stamp=ros::Time::now();m.ns="vehicle";m.id=0;m.type=visualization_msgs::Marker::CUBE;m.action=visualization_msgs::Marker::ADD;
    const double center=(wheelbase_+front_overhang_-rear_overhang_)*.5;m.pose.position.x=it->x+center*std::cos(it->yaw);m.pose.position.y=it->y+center*std::sin(it->yaw);m.pose.position.z=.02;m.pose.orientation=Quaternion(it->yaw);m.scale.x=wheelbase_+front_overhang_+rear_overhang_;m.scale.y=vehicle_width_;m.scale.z=.04;m.color.r=it->gear>0?.1f:.2f;m.color.g=it->gear>0?.65f:.25f;m.color.b=it->gear>0?.2f:.8f;m.color.a=.75f;vehicle_pub_.publish(m);
    visualization_msgs::Marker label=m;label.id=1;label.ns="vehicle_state";label.type=visualization_msgs::Marker::TEXT_VIEW_FACING;label.text=it->gear>0?"FORWARD":"REVERSE";label.pose.position.x=it->x;label.pose.position.y=it->y;label.pose.position.z=.12;label.pose.orientation.w=1;label.scale.x=0;label.scale.y=0;label.scale.z=.07;label.color.a=1;vehicle_pub_.publish(label);
  }

  ros::NodeHandle node_, private_; ros::Publisher path_pub_, trajectory_pub_, markers_pub_, vehicle_pub_; ros::Timer playback_timer_;
  std::string planner_,mode_,scene_path_,results_root_,batch_summary_; bool stay_alive_=true; double playback_speed_=1.0; ros::Time playback_start_;
  double sample_spacing_=0.01,safety_margin_=0.02,collision_step_=0.005,terminal_reverse_distance_=0.2,time_limit_=10;
  double motion_epsilon_=1e-4,short_segment_threshold_=0.01,wheelbase_=0.143,front_overhang_=0.036,rear_overhang_=0.032,vehicle_width_=0.191,max_steering_angle_=0.3491;
  be::TimingParameters timing_; be::Scene last_scene_; std::vector<be::TrajectoryPoint> last_trajectory_;
};
}  // namespace

int main(int argc,char**argv){ros::init(argc,argv,"brs_experiment");ExperimentNode node;if(!node.Initialize())return 1;if(node.stay_alive())ros::spin();return 0;}
