#include "traffic/TrainingData.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
using namespace traffic;
void need(bool value,const char* why){if(!value)throw std::runtime_error(why);}
std::string read(const std::filesystem::path& path){std::ifstream in(path);return {std::istreambuf_iterator<char>(in),{}};}
int main(){try{
    TrafficLight a;a.id=1;a.a={100,5};a.b={100,20};a.outDirection={1,0};a.queueThresholdPercent=50;
    auto b=a;b.id=2;b.a={5,100};b.b={20,100};b.outDirection={0,1};std::vector<TrafficLight> lights{a,b};auto regions=defaultSignalRegions(lights);
    QueueConfig queue{11,26,37,.05,false};configureTrainingCameras(lights,regions,queue);
    need(lights[0].cameraRangeMetres==37 && regions[0].depth==37 && lights[0].queueThresholdPercent==50,"Camera range changed the independent detector threshold");
    auto root=std::filesystem::temp_directory_path()/("classification-test-"+std::to_string(std::random_device{}()));
    TrainingOptions options;options.practical=true;TrainingRecorder recorder;recorder.open(root.u8string(),42,queue,{},60,8,3,0,2,options);
    Simulation simulation(Map(220,220,std::vector<Tile>(48400,Tile::Road)),42);simulation.setTrafficLights(lights);simulation.saveTrafficLights((root/"map.png.signals").u8string());
    simulation.loadTrafficLights((root/"map.png.signals").u8string());const auto& saved=simulation.trafficLights()[0];
    need(saved.cameraRangeMetres==37 && saved.shortQueueMetres==11 && saved.moderateQueueMetres==26 && saved.queueThresholdPercent==50,"Named camera fields did not round-trip independently");
    TrainingSnapshot state;state.groups[0].category=3;state.groups[0].phase=2;state.groups[0].phaseAge=7;state.groups[0].tgCountdown=8;
    state.groups[0].metres=999;state.groups[0].visibleVehicles=999;state.groups[0].density=999;state.groups[0].flowRate=999;
    state.actionMask={0,0,1};auto next=state;next.time=1;recorder.transition(state,-1,next,true,false);recorder.close();
    const auto values=classificationFeatures(state);need(values.size()==10 && values[0]==3 && values[1]==2 && values[2]==7 && values[3]==-1 && values[4]==8,"Classification feature order or dimensions wrong");
    const auto text=read(root/"transitions.jsonl"),meta=read(root/"metadata.json");
    need(text.find("\"features_per_group\":5")!=std::string::npos && text.find("\"queue_code\":[3,0]")!=std::string::npos && text.find("\"observation\":[3,2,7,-1,8")!=std::string::npos && text.find("999")==std::string::npos,"Continuous measurements leaked into classification transitions");
    need(text.find("\"session_id\":")!=std::string::npos && meta.find("traffic_queue_class_v1")!=std::string::npos && meta.find("\"duration_s\"")==std::string::npos,"Missing version/session metadata");
    HoldSignalController controller;controller.begin(lights,regions,0,60,2,1,1,8);controller.update(lights,1);controller.update(lights,3);controller.update(lights,4);
    state.time=4;state.groups[1].phase=0;state.groups[1].category=0;state.groups[1].visibleVehicles=99;state.groups[1].metres=99;
    controller.annotate(state,true,true);need(state.actionMask==std::vector<int>({0,0,1}),"An empty red group remained selectable through hidden camera metrics");
    state.groups[1].category=1;state.groups[1].visibleVehicles=0;state.groups[1].metres=0;controller.annotate(state,true,true);
    need(state.actionMask==std::vector<int>({0,1,1}),"A queued red group needs hidden vehicle detections to be selectable");
    state.groups[1].phase=1;controller.annotate(state,true,true);need(state.actionMask[1]==0,"A yellow queued group remained selectable");
    state.groups[1].phase=2;controller.annotate(state,true,true);need(state.actionMask[1]==0,"A green queued group remained selectable");
    state.groups[1].phase=0;controller.request(1);controller.update(lights,4);controller.annotate(state,true,true);
    need(state.actionMask==std::vector<int>({0,0,1}) && controller.greenCountdown(0,4)==8,"Queue-aware masking shortened or unlocked Tg");
    controller.update(lights,12);controller.update(lights,13);controller.update(lights,15);
    state.time=16;state.groups[0].phase=0;state.groups[1].phase=2;state.groups[0].category=state.groups[1].category=0;
    controller.annotate(state,true,true);need(state.actionMask==std::vector<int>({0,0,1}),"All-empty approaches do not yield hold-only");
    controller.update(lights,73);need(controller.forced() && controller.greenCountdown(1,73)==8,"Maximum red did not force relief for an empty red group");
    controller.update(lights,81);controller.update(lights,82);controller.update(lights,84);
    need(controller.greenGroup()==0,"Queue masking prevented the full forced Tg/yellow/Tr sequence from serving an empty group");
    auto bad=queue;bad.moderateLimit=bad.horizon;bool rejected=false;try{configureTrainingCameras(lights,regions,bad);}catch(const std::invalid_argument&){rejected=true;}need(rejected,"Unreachable long class was accepted");
    std::cout<<"Five-feature inputs, queue-aware masks, full clearance and forced empty-group relief passed\n";
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
