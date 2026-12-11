#include <ros/ros.h>
#include <geometry_msgs/PointStamped.h>
#include <interactive_markers/interactive_marker_server.h>
#include <interactive_markers/menu_handler.h>
#include <std_srvs/Trigger.h>
#include <visualization_msgs/InteractiveMarker.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <sstream>
#include <string>

#include "brs_experiment/scene_io.hpp"

namespace fs = std::filesystem;
namespace be = brs_experiment;
namespace {
geometry_msgs::Quaternion Q(double yaw){geometry_msgs::Quaternion q;q.z=std::sin(yaw/2);q.w=std::cos(yaw/2);return q;}
double Yaw(const geometry_msgs::Quaternion&q){return std::atan2(2*(q.w*q.z+q.x*q.y),1-2*(q.y*q.y+q.z*q.z));}

class SceneEditor {
 public:
  SceneEditor():private_("~"),server_("brs_scene_editor"){}
  bool Initialize(){
    private_.param("template_scene",template_file_,std::string());
    private_.param("tasks_root",tasks_root_,std::string());
    private_.param("default_obstacle_length",default_length_,0.17);
    private_.param("default_obstacle_width",default_width_,0.17);
    if(template_file_.empty()||tasks_root_.empty()){ROS_ERROR("template_scene and tasks_root are required");return false;}
    std::string error;if(!be::LoadScene(template_file_,&scene_,&error)){ROS_ERROR("%s",error.c_str());return false;}
    menu_.insert("Save scene",boost::bind(&SceneEditor::MenuSave,this,_1));
    menu_.insert("Delete this obstacle",boost::bind(&SceneEditor::MenuDelete,this,_1));
    save_=private_.advertiseService("save",&SceneEditor::SaveService,this);
    reload_=private_.advertiseService("reload",&SceneEditor::ReloadService,this);
    add_=private_.advertiseService("add_obstacle",&SceneEditor::AddService,this);
    remove_=private_.advertiseService("delete_last_obstacle",&SceneEditor::DeleteService,this);
    clicked_=node_.subscribe("/clicked_point",10,&SceneEditor::Clicked,this);
    Rebuild();
    ROS_INFO("Scene editor ready. Drag/rotate markers; /clicked_point adds a box; call ~save when finished.");
    return true;
  }
 private:
  visualization_msgs::InteractiveMarker Make(const std::string&name,const be::Pose2d&pose,double length,double width,float r,float g,float b){
    visualization_msgs::InteractiveMarker marker;marker.header.frame_id=scene_.frame_id;marker.name=name;marker.description=name;marker.scale=std::max(.20,std::max(length,width)*1.5);marker.pose.position.x=pose.x;marker.pose.position.y=pose.y;marker.pose.orientation=Q(pose.yaw);
    visualization_msgs::Marker body;body.type=(name=="start"||name=="goal")?visualization_msgs::Marker::ARROW:visualization_msgs::Marker::CUBE;body.scale.x=length;body.scale.y=width;body.scale.z=.04;body.color.r=r;body.color.g=g;body.color.b=b;body.color.a=.8;
    visualization_msgs::InteractiveMarkerControl visible;visible.always_visible=true;visible.markers.push_back(body);marker.controls.push_back(visible);
    visualization_msgs::InteractiveMarkerControl move;move.name="move_xy";move.interaction_mode=visualization_msgs::InteractiveMarkerControl::MOVE_PLANE;move.orientation.w=1;move.orientation.z=1;marker.controls.push_back(move);
    visualization_msgs::InteractiveMarkerControl rotate;rotate.name="rotate_z";rotate.interaction_mode=visualization_msgs::InteractiveMarkerControl::ROTATE_AXIS;rotate.orientation.w=1;rotate.orientation.z=1;marker.controls.push_back(rotate);
    return marker;
  }
  void Rebuild(){server_.clear();server_.insert(Make("start",scene_.start,.20,.04,.1,.7,.2),boost::bind(&SceneEditor::Feedback,this,_1));server_.insert(Make("goal",scene_.goal,.20,.04,.65,.2,.75),boost::bind(&SceneEditor::Feedback,this,_1));for(const auto&o:scene_.obstacles){be::Pose2d p{o.x,o.y,o.yaw};server_.insert(Make(o.id,p,o.length,o.width,.75,.12,.12),boost::bind(&SceneEditor::Feedback,this,_1));menu_.apply(server_,o.id);}server_.applyChanges();}
  void Feedback(const visualization_msgs::InteractiveMarkerFeedbackConstPtr&f){
    const double x=f->pose.position.x,y=f->pose.position.y,yaw=Yaw(f->pose.orientation);
    if(f->marker_name=="start")scene_.start={x,y,yaw};else if(f->marker_name=="goal")scene_.goal={x,y,yaw};else for(auto&o:scene_.obstacles)if(o.id==f->marker_name){o.x=x;o.y=y;o.yaw=yaw;break;}
  }
  bool Valid(std::string*error)const{auto inside=[&](double x,double y){return x>=scene_.bounds[0]&&x<=scene_.bounds[1]&&y>=scene_.bounds[2]&&y<=scene_.bounds[3];};if(!inside(scene_.start.x,scene_.start.y)||!inside(scene_.goal.x,scene_.goal.y)){*error="start or goal is outside workspace";return false;}for(const auto&o:scene_.obstacles)if(!inside(o.x,o.y)||o.length<=0||o.width<=0){*error="invalid obstacle "+o.id;return false;}return true;}
  bool Save(std::string*message){std::string error;if(!Valid(&error)){*message=error;return false;}fs::create_directories(tasks_root_);int next=1;for(const auto&e:fs::directory_iterator(tasks_root_))if(e.is_directory()){const auto n=e.path().filename().string();if(n.rfind("task_",0)==0)try{next=std::max(next,std::stoi(n.substr(5))+1);}catch(...){} }scene_.task_id=next;std::ostringstream name;name<<"task_"<<std::setw(3)<<std::setfill('0')<<next;const fs::path file=fs::path(tasks_root_)/name.str()/"scene.yaml";if(!be::SaveScene(file.string(),scene_,&error)){*message=error;return false;}*message=file.string();return true;}
  bool SaveService(std_srvs::Trigger::Request&,std_srvs::Trigger::Response&r){r.success=Save(&r.message);if(r.success)ROS_INFO("Saved %s",r.message.c_str());return true;}
  bool ReloadService(std_srvs::Trigger::Request&,std_srvs::Trigger::Response&r){r.success=be::LoadScene(template_file_,&scene_,&r.message);if(r.success){Rebuild();r.message="template reloaded";}return true;}
  void AddAt(double x,double y){be::Obstacle o;int index=1;for(;;++index){o.id="box_"+std::to_string(index);if(std::none_of(scene_.obstacles.begin(),scene_.obstacles.end(),[&](const be::Obstacle&v){return v.id==o.id;}))break;}o.x=x;o.y=y;o.length=default_length_;o.width=default_width_;scene_.obstacles.push_back(o);Rebuild();}
  bool AddService(std_srvs::Trigger::Request&,std_srvs::Trigger::Response&r){AddAt(.5*(scene_.bounds[0]+scene_.bounds[1]),.5*(scene_.bounds[2]+scene_.bounds[3]));r.success=true;r.message=scene_.obstacles.back().id;return true;}
  bool DeleteService(std_srvs::Trigger::Request&,std_srvs::Trigger::Response&r){if(scene_.obstacles.empty()){r.success=false;r.message="no obstacle";}else{r.message=scene_.obstacles.back().id;scene_.obstacles.pop_back();Rebuild();r.success=true;}return true;}
  void Clicked(const geometry_msgs::PointStampedConstPtr&p){if(p->header.frame_id!=scene_.frame_id){ROS_WARN("clicked_point frame must be %s",scene_.frame_id.c_str());return;}AddAt(p->point.x,p->point.y);}
  void MenuSave(const visualization_msgs::InteractiveMarkerFeedbackConstPtr&){std::string m;if(Save(&m))ROS_INFO("Saved %s",m.c_str());else ROS_ERROR("Save rejected: %s",m.c_str());}
  void MenuDelete(const visualization_msgs::InteractiveMarkerFeedbackConstPtr&f){if(f->marker_name=="start"||f->marker_name=="goal")return;scene_.obstacles.erase(std::remove_if(scene_.obstacles.begin(),scene_.obstacles.end(),[&](const be::Obstacle&o){return o.id==f->marker_name;}),scene_.obstacles.end());Rebuild();}
  ros::NodeHandle node_,private_;interactive_markers::InteractiveMarkerServer server_;interactive_markers::MenuHandler menu_;ros::ServiceServer save_,reload_,add_,remove_;ros::Subscriber clicked_;be::Scene scene_;std::string template_file_,tasks_root_;double default_length_=0.17,default_width_=0.17;
};
}
int main(int argc,char**argv){ros::init(argc,argv,"brs_scene_editor");SceneEditor node;if(!node.Initialize())return 1;ros::spin();return 0;}
