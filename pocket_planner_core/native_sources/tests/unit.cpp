#include <pocket_planner/planner.hpp>
#include "../src/core.hpp"
#include "../src/path_output.hpp"
#include <iostream>
#include <stdexcept>
void require(bool v,const char*message){if(!v)throw std::runtime_error(message);}
int main() {
 using namespace mp;
 try {
  Scene s{};s.boundary={{-2,-2,0},{2,-2,0},{2,2,0},{-2,2,0}};
  s.truck={.179,.032,.191,.143,.3928475285683102};s.start={.7,0,0};s.goal={0,0,0};s.tail=.2;
  Params p;p.margin=.01;p.step=.005;p.positionTolerance=1e-6;
  World free(s,p);require(!free.collision({0,0,0}),"free body");
  require(free.collision({1.9,0,0}),"front must stay in workspace");
  s.obstacles={{{.10,-.01,0},{.11,-.01,0},{.11,.01,0},{.10,.01,0}}};
  World occupied(s,p);require(occupied.collision({0,0,0}),"contained polygon hits full body");
  require(!occupied.check({.7,0,0},{{.7,0,0,-1}},.5),"continuous sweep catches obstacle");
  Path path={{.17,0,0,1},{.23,.7,.7,-1},{.10,0,0,-1}};
  const Pose start{},goal=endpoint(start,path);
  auto j=pathOutput(start,goal,path,.05);
  require(j["samples"].size()==11,"uniform sample count");
  require(std::abs(j["samples"][3]["s"].get<double>()-.15)<1e-12,"uniform s");
  require(j["events"].size()==2,"gear and steering events");
  require(std::abs(j["events"][0]["s"].get<double>()-.17)<1e-12,"event exact arc length");
  require(j["samples"].back()["direction"]==-1,"terminal left side");
  Path right={{.2,0,0,1},{.2,1,1,-1}};
  auto jr=pathOutput(start,endpoint(start,right),right,.1);
  require(jr["samples"][2]["direction"]==-1,"event grid point right gear");
  require(jr["samples"][2]["kappa"]==1.0,"event grid point right curvature");
  auto reverse=pathOutput(start,endpoint(start,Path{{.3,1,1,-1}}),{{.3,1,1,-1}},.05);
  require(reverse["samples"].back()["yaw"].get<double>()<0,"reverse heading derivative sign");
  require(reverse["samples"].back()["kappa"]==1.0,"physical curvature remains positive in reverse");
  json req={{"schema_version",1},{"frame_id","map"},{"workspace",{{-1,-1},{2,-1},{2,1},{-1,1}}},
   {"obstacles",json::array()},{"start",{.7,0,0}},{"goal",{0,0,0}},
   {"planning",{{"time_limit",3},{"sample_spacing",.01},{"terminal_reverse_distance",.2}}}};
  for(const auto& method:{"BRS","HA"}) {
   auto result=pocket_planner::plan(req,method);
   if(!result.value("success",false))std::cerr<<result.dump(2)<<"\n";
   require(result.value("success",false),"straight reverse API query");
   require(result["samples"].back()["direction"]==-1,"terminal reverse");
   require(result["planning_time"].is_number(),"numeric time");
   require(result.contains("environment"),"environment echo");
  }
  req["workspace"]={{0,0},{1,1},{1,0},{0,1}};
  auto bad=pocket_planner::plan(req,"BRS");require(!bad.value("success",true)&&bad["status"]=="invalid_request","self-intersection rejected");
  std::cout<<"Geometry, uniform sampling, event sides, and BRS/HA API checks passed.\n";return 0;
 }catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}
}
