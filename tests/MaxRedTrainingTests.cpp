#include "traffic/TrainingData.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <random>
#include <stdexcept>
using namespace traffic;
namespace {
void need(bool value,const char* message){if(!value)throw std::runtime_error(message);}
bool near(double a,double b){return std::abs(a-b)<1e-6;}
std::string read(const std::filesystem::path& path){std::ifstream f(path);return {std::istreambuf_iterator<char>(f),{}};}
}
int main(){try{
    TrafficLight a;a.id=1;a.a={100,0};a.b={100,20};a.outDirection={1,0};
    auto b=a;b.id=2;b.a={0,100};b.b={20,100};b.outDirection={0,1};
    std::vector<TrafficLight> lights{a,b};auto regions=defaultSignalRegions(lights);HoldSignalController hold;
    hold.begin(lights,regions,0,0,2,1,1,5);hold.update(lights,1);hold.update(lights,3);
    for(int t=4;t<=10000;++t){hold.update(lights,t);need(hold.greenGroup()==0 && !hold.forced(),"Disabled maximum red forced a switch");}
    need(hold.decisionReady(10000),"A disabled red deadline blocked voluntary decisions");
    TrainingSnapshot state;state.time=10000;state.groups[0].phase=2;state.groups[1].phase=0;state.groups[1].category=3;
    hold.annotate(state,true,true);need(state.actionMask==std::vector<int>({0,1,1}),"Disabled maximum red masked a queued red group");
    hold.request(1);hold.update(lights,10000);need(near(hold.greenCountdown(0,10000),5),"Voluntary switch bypassed Tg with maximum red off");
    hold.request(-1);hold.update(lights,10004.9);need(lights[0].phase(10004.9)==LightPhase::Green,"Tg ended early");
    hold.update(lights,10005);need(lights[0].phase(10005)==LightPhase::Yellow,"Tg did not lead to yellow");
    hold.update(lights,10006);need(near(hold.countdown(1,10006),2),"Yellow skipped full Tr");
    hold.request(0);hold.update(lights,10007.9);need(hold.greenGroup()==-1,"Request interrupted Tr");
    hold.update(lights,10008);need(hold.greenGroup()==1 && !hold.forced(),"Wrong target after voluntary clearance");
    hold.request(0);hold.update(lights,10008.5);need(hold.greenCountdown(1,10008.5)<0,"Disabled maximum red bypassed minimum green");
    hold.update(lights,10009);need(near(hold.greenCountdown(1,10009),5),"Valid request was lost after minimum green");hold.stop(lights);
    hold.begin(lights,regions,0,5,2,1,1,5);hold.update(lights,1);hold.update(lights,3);hold.update(lights,6);
    need(hold.forced() && near(hold.greenCountdown(0,6),5),"Enabled maximum red no longer forces full Tg");hold.stop(lights);
    const auto folder=std::filesystem::temp_directory_path()/("traffic-max-red-"+std::to_string(std::random_device{}()));
    TrainingOptions options;options.practical=true;options.minGreen=1;TrainingRecorder recorder;
    recorder.open(folder.u8string(),42,{}, {},0,2,1,0,2,options);
    auto next=state;next.time+=1;recorder.transition(state,-1,next,true,false);
    bool rejected=false;try{recorder.transition(state,-1,next,true,true);}catch(const std::invalid_argument&){rejected=true;}
    need(rejected,"Recorder accepted a forced deadline with maximum red off");recorder.close();
    need(read(folder/"metadata.json").find("\"max_red_enabled\":false,\"max_red_s\":0")!=std::string::npos,"Dataset lost disabled maximum-red metadata");
    need(read(folder/"transitions.jsonl").find("\"max_red_enabled\":false")!=std::string::npos,"Transition lost maximum-red mode");
    std::cout<<"Optional maximum red, long holds, voluntary decisions, full safety timers and mode recording passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
