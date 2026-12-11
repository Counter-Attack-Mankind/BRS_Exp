#include <pocket_planner/planner.hpp>
#include <fstream>
#include <iostream>
#ifndef POCKET_DEFAULT_METHOD
#define POCKET_DEFAULT_METHOD "BRS"
#endif
int main(int argc,char**argv) {
 try {
  std::string method=POCKET_DEFAULT_METHOD,input,output;
  for(int i=1;i<argc;i++){std::string a=argv[i];
   if(a=="--help"){std::cout<<"pocket_planner_cli --method BRS|HA --input query.json --output path.json\n";return 0;}
   if((a=="--method"||a=="--input"||a=="--request"||a=="--output")&&i+1<argc){
    std::string v=argv[++i];if(a=="--method")method=v;else if(a=="--output")output=v;else input=v;
   }else throw std::runtime_error("Unknown or incomplete option: "+a);
  }
  nlohmann::json req;if(input.empty())std::cin>>req;else{std::ifstream f(input);if(!f)throw std::runtime_error("Cannot open input.");f>>req;}
  auto result=pocket_planner::plan(req,method);
  if(output.empty())std::cout<<result.dump(2)<<"\n";else{std::ofstream f(output);if(!f)throw std::runtime_error("Cannot open output.");f<<result.dump(2)<<"\n";}
  return result.value("success",false)?0:2;
 }catch(const std::exception&e){std::cerr<<e.what()<<"\n";return 1;}
}
