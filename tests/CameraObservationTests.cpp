#include "traffic/TrainingData.hpp"
#include <chrono>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
using namespace traffic;
void need(bool value,const char* why){if(!value)throw std::runtime_error(why);}
int main(){try{
    TrainingSnapshot state;state.groups.resize(3);state.totalWaitByGroup.resize(3);state.observedDelayByGroup.resize(3);
    for(auto& g:state.groups){g.category=3;g.phase=0;g.phaseAge=10;}
    state.groups[1].category=2;state.groups[0].phase=2;state.actionMask={0,1,1,1};state.decisionReady=true;
    std::vector<SignalRegion> cameras{{11,0,50,0},{12,0,50,0},{13,0,50,0},{14,1,50,0},{15,2,50,0}};
    const int codes[]{1,3,1,2,3};for(int i=0;i<5;++i)state.lights[cameras[i].lightId].category=codes[i];
    auto features=cameraClassificationFeatures(state,cameras);need(features.size()==17,"Wrong camera/group feature width");
    need(std::vector<double>(features.begin(),features.begin()+5)==std::vector<double>({1,3,1,2,3}),"Cameras were combined or reordered");
    auto other=state;other.lights[11].category=3;other.lights[13].category=2;
    need(classificationFeatures(state)==classificationFeatures(other) && features!=cameraClassificationFeatures(other,cameras),"Individual camera patterns were lost");
    need(features[5]==2 && features[6]==10 && features[7]==-1 && features[8]==-1,"Group timer/state order changed");
    auto incomplete=state;incomplete.lights.erase(12);bool rejected=false;try{cameraClassificationFeatures(incomplete,cameras);}catch(const std::invalid_argument&){rejected=true;}need(rejected,"Missing camera silently became an empty queue");
    const auto folder=std::filesystem::temp_directory_path()/("traffic-camera-test-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));
    TrainingOptions options;options.practical=true;options.cameras=cameras;TrainingRecorder recorder;recorder.open(folder.u8string(),71,{}, {},60,8,3,0,3,options);
    auto next=state;next.time=1;recorder.transition(state,-1,next,true,false);recorder.close();
    auto read=[](const auto& p){std::ifstream in(p);return std::string(std::istreambuf_iterator<char>(in),{});};
    need(read(folder/"metadata.json").find("\"camera_count\":5,\"observation_size\":17")!=std::string::npos,"Camera layout missing from metadata");
    auto row=read(folder/"transitions.jsonl");need(row.find("\"schema\":6")!=std::string::npos && row.find("\"camera_queue_code\":[1,3,1,2,3]")!=std::string::npos,"Camera classes missing from transition");
    std::filesystem::remove_all(folder);std::cout<<"Independent camera inputs, timer layout, missing-camera rejection and schema-6 recording passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
