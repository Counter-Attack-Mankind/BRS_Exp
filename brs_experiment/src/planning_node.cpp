#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/UInt64.h>
#include <nav_msgs/Path.h>
#include <brs_experiment/SetObjectPose.h>
#include <brs_experiment_msgs/Trajectory.h>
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
  geometry_msgs::Quaternion q; q.z = std::sin(yaw / 2.0); q.w = std::cos(yaw / 2.0); return q;
}
Json Polygon(const scene::SceneObstacle& o) {
  Json vertices = Json::array();
  const double c=std::cos(o.yaw),s=std::sin(o.yaw),hx=o.length/2,hy=o.width/2;
  for(const auto&p:std::vector<std::pair<double,double>>{{-hx,-hy},{hx,-hy},{hx,hy},{-hx,hy}})
    vertices.push_back({o.x+c*p.first-s*p.second,o.y+s*p.first+c*p.second});
  return vertices;
}
std::string Stamp() {
  const auto now=std::chrono::system_clock::now();
  const auto ms=std::chrono::duration_cast<std::chrono::milliseconds>(now.time_since_epoch())%1000;
  const std::time_t value=std::chrono::system_clock::to_time_t(now);std::tm tm{};localtime_r(&value,&tm);
  std::ostringstream out;out<<std::put_time(&tm,"%Y%m%d_%H%M%S")<<'_'<<std::setw(3)<<std::setfill('0')<<ms.count();return out.str();
}

struct PlanningResult {
  scene::SceneSnapshot scene;
  std::string planner;
  Json request, response;
  be::ProcessedPath path;
  std::vector<be::TrajectoryPoint> trajectory;
  double timing_seconds=0.0;
  bool success=false;
  std::string error, result_directory;
};

class PlanningNode {
 public:
  PlanningNode():private_("~"){}
  ~PlanningNode(){if(worker_.joinable())worker_.join();}
  bool Initialize(){
    if(!scenario_.Load(private_)||!LoadConfiguration())return false;
    command_=private_.serviceClient<brs_experiment::SetObjectPose>("/simulation/set_object_pose");
    if(!command_.waitForExistence(ros::Duration(10.0))){ROS_ERROR("Simulation service unavailable");return false;}
    visualizer_.Initialize(private_,scenario_.frame_id(),vehicle_,"/buffered_footprint_planner/markers");
    std::string error;
    if(!playback_.Initialize(private_,&visualizer_,vehicle_,playback_speed_,playback_frequency_,swept_resolution_,history_spacing_,&error)){ROS_ERROR("Playback init failed: %s",error.c_str());return false;}
    path_pub_=private_.advertise<nav_msgs::Path>("/search_path",1,true);
    trajectory_pub_=private_.advertise<brs_experiment_msgs::Trajectory>("/reference_trajectory",1,true);
    lock_sub_=private_.subscribe("/simulation/start_locked",1,&PlanningNode::LockCallback,this);
    revision_sub_=private_.subscribe("/simulation/scene_revision",1,&PlanningNode::RevisionCallback,this);
    completion_timer_=private_.createTimer(ros::Duration(.02),&PlanningNode::CompletionTimer,this);
    ROS_INFO("Live BRS/HA planning node ready for repeated scene locks");return true;
  }
 private:
  bool LoadConfiguration(){
    auto get=[&](const char*n,double*v){if(!private_.getParam(n,*v)){ROS_ERROR("Missing parameter %s",n);return false;}return true;};
    if(!get("wheel_base",&vehicle_.wheel_base)||!get("front_hang",&vehicle_.front_hang)||!get("rear_hang",&vehicle_.rear_hang)||!get("width",&vehicle_.width))return false;
    vehicle_.GenerateDisc();
    private_.param("planning/sample_spacing",sample_spacing_,.01);private_.param("planning/safety_margin",safety_margin_,.02);private_.param("planning/collision_step",collision_step_,.005);private_.param("planning/terminal_reverse_distance",terminal_reverse_,.20);private_.param("planning/time_limit",time_limit_,10.0);
    private_.param("processing/motion_epsilon",motion_epsilon_,.0001);private_.param("processing/short_segment_threshold",short_threshold_,.01);
    private_.param("timing/max_forward_speed",timing_.max_forward_speed,.25);private_.param("timing/max_reverse_speed",timing_.max_reverse_speed,.20);private_.param("timing/max_acceleration",timing_.max_acceleration,.10);private_.param("timing/max_deceleration",timing_.max_deceleration,.10);timing_.motion_epsilon=motion_epsilon_;
    private_.param("vehicle/max_steering_angle",max_steering_,.3491);private_.param("results_directory",results_root_,std::string());
    private_.param("visualization/playback_speed",playback_speed_,1.0);private_.param("visualization/playback_frequency_hz",playback_frequency_,100.0);private_.param("visualization/swept_area_resolution",swept_resolution_,.005);private_.param("visualization/body_history_spacing",history_spacing_,.005);
    return !results_root_.empty();
  }
  bool Command(std::uint8_t action,const std::string&id,brs_experiment::SetObjectPose::Response*out){brs_experiment::SetObjectPose service;service.request.action=action;service.request.object_id=id;if(!command_.call(service))return false;if(out)*out=service.response;return service.response.success;}
  bool Snapshot(scene::SceneSnapshot*out,std::string*planner,std::string*error){
    brs_experiment::SetObjectPose::Response response;
    if(!Command(brs_experiment::SetObjectPoseRequest::BEGIN_PLANNING,"",&response)){*error=response.message.empty()?"Cannot lock planning scene":response.message;return false;}
    *planner=response.planner;
    if(!Command(brs_experiment::SetObjectPoseRequest::QUERY_POSE,"vehicle_1",&response)){*error="Cannot query vehicle pose";Release();return false;}
    scene::Pose2d start{response.x,response.y,response.yaw};
    for(const auto& obstacle:scenario_.obstacles()){
      if(!Command(brs_experiment::SetObjectPoseRequest::QUERY_POSE,obstacle.id,&response)||!scenario_.SetObstaclePose(obstacle.id,response.x,response.y,response.yaw)){*error="Cannot query obstacle "+obstacle.id;Release();return false;}
    }
    *out=scenario_.Snapshot(start);return true;
  }
  void Release(){brs_experiment::SetObjectPose::Response response;Command(brs_experiment::SetObjectPoseRequest::END_PLANNING,"",&response);}
  Json Request(const scene::SceneSnapshot&s)const{Json obstacles=Json::array();for(const auto&o:s.obstacles)obstacles.push_back(Polygon(o));return{{"schema_version",1},{"frame_id",s.frame_id},{"workspace",{{s.bounds[0],s.bounds[2]},{s.bounds[1],s.bounds[2]},{s.bounds[1],s.bounds[3]},{s.bounds[0],s.bounds[3]}}},{"obstacles",obstacles},{"start",{s.start.x,s.start.y,s.start.yaw}},{"goal",{s.goal.x,s.goal.y,s.goal.yaw}},{"vehicle",{{"wheelbase",vehicle_.wheel_base},{"front_from_rear_axle",vehicle_.wheel_base+vehicle_.front_hang},{"rear_from_rear_axle",vehicle_.rear_hang},{"width",vehicle_.width},{"max_steering_angle",max_steering_}}},{"planning",{{"sample_spacing",sample_spacing_},{"safety_margin",safety_margin_},{"collision_step",collision_step_},{"terminal_reverse_distance",terminal_reverse_},{"time_limit",time_limit_}}}};}
  void LockCallback(const std_msgs::Bool::ConstPtr&message){const bool rising=message->data&&!last_locked_;last_locked_=message->data;if(!rising||planning_.exchange(true))return;if(worker_.joinable())worker_.join();scene::SceneSnapshot snapshot;std::string planner,error;if(!Snapshot(&snapshot,&planner,&error)){planning_=false;ROS_ERROR("%s",error.c_str());return;}playback_.StopAndClear();visualizer_.QueuePlanningStage(snapshot.bounds,"Planning: "+planner);visualizer_.Trigger();worker_=std::thread([this,snapshot,planner](){auto result=std::make_shared<PlanningResult>();result->scene=snapshot;result->planner=planner;result->request=Request(snapshot);try{result->response=pocket_planner::plan(result->request,planner);}catch(const std::exception&e){result->response={{"success",false},{"status","exception"},{"message",e.what()},{"planning_time",0.0}};}result->success=result->response.value("success",false);if(result->success)result->success=be::ProcessPlannerPath(result->response,motion_epsilon_,short_threshold_,&result->path,&result->error);if(result->success){const auto begin=std::chrono::steady_clock::now();result->success=be::ParameterizeByArcLength(result->path,timing_,&result->trajectory,&result->error);result->timing_seconds=std::chrono::duration<double>(std::chrono::steady_clock::now()-begin).count();}if(!result->success&&result->error.empty())result->error=result->response.value("message",result->response.value("status",std::string("planning failed")));Save(*result);{std::lock_guard<std::mutex>lock(mutex_);completed_=result;}});}
  void RevisionCallback(const std_msgs::UInt64::ConstPtr&message){if(!have_revision_){revision_=message->data;have_revision_=true;return;}if(message->data==revision_)return;revision_=message->data;if(!planning_){playback_.StopAndClear();visualizer_.ClearPlanningResults();visualizer_.Trigger();nav_msgs::Path empty;empty.header.frame_id=scenario_.frame_id();empty.header.stamp=ros::Time::now();path_pub_.publish(empty);}}
  void CompletionTimer(const ros::TimerEvent&){std::shared_ptr<PlanningResult> result;{std::lock_guard<std::mutex>lock(mutex_);result.swap(completed_);}if(!result)return;if(result->success)Publish(*result);else{visualizer_.QueuePlanningStage(result->scene.bounds,"Planning failed: "+result->error);visualizer_.Trigger();ROS_ERROR("%s planning failed: %s",result->planner.c_str(),result->error.c_str());}Release();planning_=false;}
  void Publish(const PlanningResult&r){const ros::Time stamp=ros::Time::now();nav_msgs::Path path;path.header.frame_id=r.scene.frame_id;path.header.stamp=stamp;for(const auto&p:r.path.points){geometry_msgs::PoseStamped q;q.header=path.header;q.pose.position.x=p.x;q.pose.position.y=p.y;q.pose.orientation=Quaternion(p.yaw);path.poses.push_back(q);}path_pub_.publish(path);brs_experiment_msgs::Trajectory message;message.header=path.header;message.task_id=r.scene.task_id;message.planner=r.planner;message.result_directory=r.result_directory;for(const auto&p:r.trajectory){brs_experiment_msgs::TrajectoryPoint q;q.time=p.time;q.x=p.x;q.y=p.y;q.yaw=p.yaw;q.velocity=p.velocity;q.acceleration=p.acceleration;q.gear=p.gear;message.points.push_back(q);}trajectory_pub_.publish(message);auto visual=be::ToVisualizationTrajectory(r.trajectory,r.path.points,vehicle_);std::string error;if(!playback_.Start(visual,&error))ROS_ERROR("Playback failed: %s",error.c_str());visualizer_.ClearPlanningStage();visualizer_.Trigger();ROS_INFO("%s succeeded: %.3f m, %d changes, %.3f s; %s",r.planner.c_str(),r.path.length,r.path.gear_changes,r.trajectory.back().time,r.result_directory.c_str());}
  void Save(PlanningResult&r)const{try{fs::path base=fs::path(results_root_)/"simulation"/r.planner;fs::create_directories(base);fs::path dir=base/(Stamp()+"_task_000");int suffix=1;while(fs::exists(dir))dir=base/(Stamp()+"_task_000_"+std::to_string(suffix++));fs::create_directories(dir);r.result_directory=dir.string();be::Scene value;value.task_id=r.scene.task_id;value.frame_id=r.scene.frame_id;value.bounds=r.scene.bounds;value.start={r.scene.start.x,r.scene.start.y,r.scene.start.yaw};value.goal={r.scene.goal.x,r.scene.goal.y,r.scene.goal.yaw};for(const auto&o:r.scene.obstacles)value.obstacles.push_back({o.id,o.x,o.y,o.yaw,o.length,o.width});std::string error;be::SaveScene((dir/"scene.yaml").string(),value,&error);std::ofstream(dir/"request.json")<<std::setw(2)<<r.request<<'\n';std::ofstream(dir/"raw_planner_response.json")<<std::setw(2)<<r.response<<'\n';std::ofstream p(dir/"processed_path.csv");p<<"s,x,y,yaw,kappa,direction\n"<<std::setprecision(17);for(const auto&a:r.path.points)p<<a.s<<','<<a.x<<','<<a.y<<','<<a.yaw<<','<<a.kappa<<','<<a.direction<<'\n';std::ofstream t(dir/"reference_trajectory.csv");t<<"time,x,y,yaw,velocity,acceleration,gear\n"<<std::setprecision(17);for(const auto&a:r.trajectory)t<<a.time<<','<<a.x<<','<<a.y<<','<<a.yaw<<','<<a.velocity<<','<<a.acceleration<<','<<a.gear<<'\n';std::ofstream e(dir/"path_events.csv");e<<"s,x,y,yaw,direction_before,direction_after,kappa_before,kappa_after,type,retained,note\n";for(const auto&a:r.path.events)e<<std::setprecision(17)<<a.s<<','<<a.x<<','<<a.y<<','<<a.yaw<<','<<a.before<<','<<a.after<<','<<a.kappa_before<<','<<a.kappa_after<<','<<a.type<<','<<(a.retained?1:0)<<','<<'"'<<a.note<<'"'<<'\n';Json summary={{"task_id",r.scene.task_id},{"planner",r.planner},{"success",r.success},{"failure_reason",r.success?"":r.error},{"search_planning_time",r.response.value("planning_time",0.0)},{"time_parameterization_time",r.timing_seconds},{"path_length",r.path.length},{"gear_changes",r.path.gear_changes},{"curvature_jumps",r.path.curvature_jumps},{"trajectory_total_time",r.trajectory.empty()?0.0:r.trajectory.back().time}};std::ofstream(dir/"summary.json")<<std::setw(2)<<summary<<'\n';}catch(const std::exception&e){ROS_ERROR("Result save failed: %s",e.what());}}
  ros::NodeHandle private_;ScenarioManager scenario_;VehicleParameter vehicle_;visualization::SceneVisualizer visualizer_;visualization::TrajectoryPlaybackVisualizer playback_;ros::ServiceClient command_;ros::Subscriber lock_sub_,revision_sub_;ros::Publisher path_pub_,trajectory_pub_;ros::Timer completion_timer_;std::thread worker_;std::atomic<bool>planning_{false};std::mutex mutex_;std::shared_ptr<PlanningResult>completed_;bool last_locked_=false,have_revision_=false;std::uint64_t revision_=0;
  be::TimingParameters timing_;double sample_spacing_=.01,safety_margin_=.02,collision_step_=.005,terminal_reverse_=.2,time_limit_=10,motion_epsilon_=.0001,short_threshold_=.01,max_steering_=.3491,playback_speed_=1,playback_frequency_=100,swept_resolution_=.005,history_spacing_=.005;std::string results_root_;
};
}
int main(int argc,char**argv){ros::init(argc,argv,"brs_experiment_planning");PlanningNode node;if(!node.Initialize())return 1;ros::spin();return 0;}
