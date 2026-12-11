#include <pocket_planner/planner.hpp>
#include "core.hpp"
#include "path_output.hpp"
namespace {
using namespace mp;
double num(const json&j,const char*k,double d,bool zero=false) {
 double v=j.value(k,d);if(!std::isfinite(v)||(zero?v<0:v<=0))throw std::invalid_argument(std::string("Invalid parameter: ")+k);return v;
}
int integer(const json&j,const char*k,int d,int lo,int hi) {
 if(j.contains(k)&&!j[k].is_number_integer())throw std::invalid_argument(std::string("Integer required: ")+k);
 int v=j.value(k,d);if(v<lo||v>hi)throw std::invalid_argument(std::string("Out of range: ")+k);return v;
}
Pose inputPose(const json&j) {
 if(!j.is_array()||j.size()!=3)throw std::invalid_argument("Pose needs x,y,yaw.");
 Pose q=pose(j);if(!std::isfinite(q.x)||!std::isfinite(q.y)||!std::isfinite(q.t))throw std::invalid_argument("Nonfinite pose.");q.t=wrap(q.t);return q;
}
double cross(Pose a,Pose b,Pose c){return (b.x-a.x)*(c.y-a.y)-(b.y-a.y)*(c.x-a.x);}
bool on(Pose a,Pose b,Pose p) {
 double e=1e-12*(1+distance(a,b));return std::abs(cross(a,b,p))<=e&&p.x>=std::min(a.x,b.x)-e&&p.x<=std::max(a.x,b.x)+e&&p.y>=std::min(a.y,b.y)-e&&p.y<=std::max(a.y,b.y)+e;
}
bool intersection(Pose a,Pose b,Pose c,Pose d) {
 double u=cross(a,b,c),v=cross(a,b,d),w=cross(c,d,a),z=cross(c,d,b);
 return (((u>0&&v<0)||(u<0&&v>0))&&((w>0&&z<0)||(w<0&&z>0)))||on(a,b,c)||on(a,b,d)||on(c,d,a)||on(c,d,b);
}
std::vector<Pose> polygon(const json&j,bool convex) {
 if(!j.is_array()||j.size()<3||j.size()>10000)throw std::invalid_argument("Polygon needs 3 to 10000 vertices.");
 std::vector<Pose> p;
 for(const auto&v:j) {deadline();if(!v.is_array()||v.size()!=2)throw std::invalid_argument("Vertex needs x,y.");
  double x=v[0],y=v[1];if(!std::isfinite(x)||!std::isfinite(y))throw std::invalid_argument("Nonfinite polygon.");p.push_back({x,y,0});}
 if(distance(p.front(),p.back())<1e-12)p.pop_back();
 if(p.size()<3)throw std::invalid_argument("Degenerate polygon.");
 for(size_t i=0;i<p.size();i++){
  if(distance(p[i],p[(i+1)%p.size()])<1e-12)throw std::invalid_argument("Zero-length edge.");
  for(size_t k=i+1;k<p.size();k++){if((k&31)==0)deadline();if(k==i+1||(i==0&&k+1==p.size()))continue;
   if(intersection(p[i],p[(i+1)%p.size()],p[k],p[(k+1)%p.size()]))throw std::invalid_argument("Self-intersecting polygon.");}}
 double area=0;for(size_t i=1;i+1<p.size();i++)area+=cross(p[0],p[i],p[i+1]);
 if(std::abs(area)<1e-14)throw std::invalid_argument("Zero polygon area.");if(area<0)std::reverse(p.begin(),p.end());
 if(convex)for(size_t i=0;i<p.size();i++)if(cross(p[i],p[(i+1)%p.size()],p[(i+2)%p.size()])<-1e-12)throw std::invalid_argument("Workspace must be convex.");
 return p;
}
std::vector<double> list(const json&j,const char*k,std::vector<double>d,double scale=1) {
 auto v=j.value(k,d);if(v.empty()||v.size()>100)throw std::invalid_argument("Invalid parameter list.");
 for(auto&x:v){if(!std::isfinite(x)||x<=0)throw std::invalid_argument("Positive list entries required.");x*=scale;}return v;
}
struct Guard{Context* old;Guard(Context&c):old(ctx){ctx=&c;}~Guard(){ctx=old;}};
}
namespace pocket_planner {
nlohmann::json plan(const nlohmann::json&req,const std::string&method) {
 using namespace mp;auto begun=Clock::now();
 json out={{"schema_version",1},{"success",false},{"status","invalid_request"},{"method",method},{"frame_id","map"},{"planning_time",0.0},
  {"length",0.0},{"sample_spacing_actual",0.0},{"samples",json::array()},{"events",json::array()},{"pieces",json::array()}};
 try {
  if(!req.is_object()||req.value("schema_version",0)!=1)throw std::invalid_argument("schema_version must equal 1.");
  if(method!="BRS"&&method!="HA")throw std::invalid_argument("method must be BRS or HA.");
  std::string frame=req.value("frame_id",std::string("map"));if(frame.empty())throw std::invalid_argument("Empty frame_id.");out["frame_id"]=frame;
  json cfg=req.value("planning",json::object()),v=req.value("vehicle",json::object());if(!cfg.is_object()||!v.is_object())throw std::invalid_argument("Invalid planning/vehicle object.");
  double limit=num(cfg,"time_limit",10),reserve=num(cfg,"return_reserve",std::min(.2,limit*.1),true);
  if(reserve>=limit)throw std::invalid_argument("return_reserve must be below time_limit.");
  Context context(limit,reserve);context.begun=begun;context.last=begun;Guard guard(context);
  double wb=num(v,"wheelbase",.143),front=num(v,"front_from_rear_axle",.179),rear=num(v,"rear_from_rear_axle",.032,true),width=num(v,"width",.191),steer=num(v,"max_steering_angle",.3491);
  if(steer>=pi/2)throw std::invalid_argument("Steering angle must be below pi/2.");
  double radius=wb/std::tan(steer),scale=15/radius;
  if(!std::isfinite(scale)||scale<1e-8||scale>1e8)throw std::invalid_argument("Unsupported vehicle scale.");
  double ds=num(cfg,"sample_spacing",.01),margin=num(cfg,"safety_margin",.01,true),step=num(cfg,"collision_step",.005),tail=num(cfg,"terminal_reverse_distance",.20);
  Pose start=inputPose(req.at("start")),goal=inputPose(req.at("goal"));auto boundary=polygon(req.at("workspace"),true);
  json obstacles=req.value("obstacles",json::array());if(!obstacles.is_array()||obstacles.size()>10000)throw std::invalid_argument("Invalid obstacles.");
  std::vector<std::vector<Pose>> polys;size_t vertices=boundary.size();
  for(const auto&ob:obstacles){auto p=polygon(ob,false);vertices+=p.size();if(vertices>100000)throw std::invalid_argument("Too many vertices.");polys.push_back(std::move(p));}
  out["environment"]={{"workspace",req.at("workspace")},{"obstacles",obstacles},{"start",req.at("start")},{"goal",req.at("goal")},
    {"vehicle",{{"wheelbase",wb},{"front_from_rear_axle",front},{"rear_from_rear_axle",rear},{"width",width},{"max_steering_angle",steer}}}};
  auto norm=[&](Pose q){q.x=(q.x-goal.x)*scale;q.y=(q.y-goal.y)*scale;
   if(!std::isfinite(q.x)||!std::isfinite(q.y)||std::abs(q.x)>1e8||std::abs(q.y)>1e8)throw std::invalid_argument("Unsupported local coordinate extent.");return q;};
  Scene s{};s.start=norm(start);s.goal=norm(goal);s.truck={front*scale,rear*scale,width*scale,wb*scale,15};s.tail=tail*scale;
  for(auto q:boundary)s.boundary.push_back(norm(q));for(auto p:polys){for(auto&q:p)q=norm(q);s.obstacles.push_back(std::move(p));}context.original=&s;
  Params params;params.margin=margin*scale;params.step=step*scale;params.verifyStep=params.step;params.deadline=limit;params.reserve=reserve;
  params.positionTolerance=num(cfg,"position_tolerance",1e-6)*scale;params.headingTolerance=num(cfg,"heading_tolerance",1e-7);
  auto& r=params.robot;r["grid_resolution"]=num(cfg,"heuristic_resolution",1/scale)*scale;r["max_grid_cells"]=integer(cfg,"max_grid_cells",1000000,100,5000000);
  r["selection_reverse_weight"]=num(cfg,"selection_reverse_weight",1.35);r["selection_gear_penalty"]=num(cfg,"selection_gear_penalty",5/scale,true)*scale;r["selection_steering_weight"]=num(cfg,"selection_steering_weight",2/scale,true)*scale;
  json b=cfg.value("brs",json::object()),h=cfg.value("ha",json::object());if(!b.is_object()||!h.is_object())throw std::invalid_argument("Invalid brs/ha settings.");
  r["reverse_lengths"]=list(b,"primitive_lengths",{4/scale,8/scale,12/scale},scale);r["prefix_lengths"]=list(b,"prefix_lengths",{4/scale,8/scale,12/scale},scale);
  r["direct_ramps"]=list(b,"direct_ramps",{4/scale,8/scale},scale);auto factors=list(b,"direct_radius_factors",{1,1.3,1.7});
  for(double x:factors)if(x<1)throw std::invalid_argument("Radius factors must be at least one.");r["direct_radius_factors"]=factors;
  r["primitive_ramp"]=num(b,"primitive_ramp",1/scale)*scale;r["reverse_xy"]=num(b,"xy_resolution",1/scale)*scale;
  auto yaw=[&](const json&j){double y=num(j,"yaw_resolution",5*pi/180);if(y<1e-4||y>pi)throw std::invalid_argument("Invalid yaw resolution.");return 2*pi/double(std::llround(2*pi/y));};
  r["reverse_yaw"]=yaw(b);r["reverse_shot_interval"]=integer(b,"shot_interval",10,1,100000);r["reverse_weight"]=num(b,"reverse_weight",1.35);
  Options o;o.zeroCandidates=integer(b,"direct_candidate_limit",3,1,1000);o.candidateLimit=integer(b,"candidate_limit",30,1,10000);o.selectionSeconds=num(b,"selection_seconds",.5,true);
  o.smallSearchSeconds=num(b,"small_search_seconds",.25,true);o.mediumSearchSeconds=num(b,"medium_search_seconds",.10,true);
  o.depth=integer(b,"prefix_depth",2,0,10);o.maxPrefix=integer(b,"prefix_state_limit",128,1,100000);o.maxCusps=integer(b,"maximum_cusps",3,0,20);
  r["maximum_cusps"]=o.maxCusps;
  o.levels=integer(b,"levels",3,1,3);o.childLevels=integer(b,"child_levels",1,1,3);o.maxNodes=integer(cfg,"max_search_nodes",150000,1,2000000);
  o.smallAngle=num(b,"small_angle_degrees",45,true);o.mediumAngle=num(b,"medium_angle_degrees",135);
  if(o.smallAngle>o.mediumAngle||o.mediumAngle>180)throw std::invalid_argument("Invalid angle thresholds.");
  auto steering=h.value("steering_fractions",std::vector<double>{-1,-.5,0,.5,1});if(steering.empty()||steering.size()>64)throw std::invalid_argument("Invalid steering fractions.");
  for(double x:steering)if(!std::isfinite(x)||std::abs(x)>1)throw std::invalid_argument("Steering fractions must be within [-1,1].");
  json ha={{"xy_resolution_m",num(h,"xy_resolution",1/scale)*scale},{"yaw_resolution_deg",yaw(h)*180/pi},{"primitive_length_m",num(h,"primitive_length",3/scale)*scale},
   {"shot_interval",integer(h,"shot_interval",5,1,100000)},{"steering_fractions",steering},{"reverse_weight",num(h,"reverse_weight",2)},
   {"gear_penalty_m",num(h,"gear_penalty",10/scale,true)*scale},{"steering_change_weight_m",num(h,"steering_change_weight",4/scale,true)*scale}};
  o.external["common_ha"]=ha;
  size_t maxOutput=static_cast<size_t>(integer(cfg,"max_output_samples",1000000,2,2000000));double eventTolerance=num(cfg,"event_curvature_tolerance",1e-8,true);
  World world(s,params);deadline();
  out["effective_parameters"]={{"minimum_turning_radius",radius},{"normalization_scale",scale},{"safety_margin",margin},{"collision_step",step},{"terminal_reverse_distance",tail},
   {"selection_metric","weighted_geometric_length"},{"time_parameterization",false},{"ha_shot_interval",ha["shot_interval"]},
   {"ha_primitive_length",double(ha["primitive_length_m"])/scale},{"small_search_seconds",o.smallSearchSeconds},{"medium_search_seconds",o.mediumSearchSeconds},
   {"position_tolerance",params.positionTolerance/scale},{"heading_tolerance",params.headingTolerance}};
  if(world.collision(s.start)){out["status"]="invalid_start";out["message"]="Buffered start vehicle intersects obstacle/workspace.";}
  else if(world.collision(s.goal)){out["status"]="invalid_goal";out["message"]="Buffered goal vehicle intersects obstacle/workspace.";}
  else {
   Result result=method=="BRS"?brs(s,world,o):search(s,world,"HA",o);
   if(!result.success)out["status"]=(result.reason=="timeout"||context.elapsed()>=context.stopAt)?"timeout":"no_path";
   else {
    context.stopAt=limit;deadline();Path physical=result.pieces;for(auto&p:physical){p.L/=scale;p.k0*=scale;p.k1*=scale;}
    Pose end=endpoint(start,physical);double pe=distance(end,goal),he=std::abs(wrap(end.t-goal.t));
    if(pe>params.positionTolerance/scale||he>params.headingTolerance)throw std::runtime_error("Terminal closure validation failed.");
    out.update(pathOutput(start,goal,physical,ds,eventTolerance,maxOutput));out["success"]=true;out["status"]="success";
    out["branch"]=result.branch;out["selection_cost"]=result.timing.J/scale;out["expanded_nodes"]=result.expanded;out["prefix_depth"]=result.prefixDepth;
    out["terminal_position_error"]=pe;out["terminal_heading_error"]=he;out["sampling_side"]="right at internal junctions; left at the final endpoint";deadline();
   }
  }
 }catch(const mp::Timeout&){out["success"]=false;out["status"]="timeout";}
 catch(const std::invalid_argument&e){out["success"]=false;out["status"]="invalid_request";out["message"]=e.what();}
 catch(const nlohmann::json::exception&e){out["success"]=false;out["status"]="invalid_request";out["message"]=e.what();}
 catch(const std::exception&e){out["success"]=false;out["status"]="error";out["message"]=e.what();}
 if(!out["success"].get<bool>()){out["length"]=0.0;out["sample_spacing_actual"]=0.0;out["samples"]=json::array();out["events"]=json::array();out["pieces"]=json::array();}
 out["planning_time"]=std::chrono::duration<double>(Clock::now()-begun).count();return out;
}
}
