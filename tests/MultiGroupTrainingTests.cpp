#include "traffic/TrainingData.hpp"
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
using namespace traffic;
void need(bool value,const char* message){if(!value)throw std::runtime_error(message);}
int main(){try{
    std::vector<TrafficLight> lights;std::vector<Entity> cars;
    for(int g=0;g<maximumSignalGroups;++g){
        for(int member=0;member<2;++member){TrafficLight l;l.id=g*2+member+1;l.a={20.+g*10,80};l.b={20.+g*10,100};l.outDirection={1,0};l.trJunction=0;l.trGroup=g;l.externallyControlled=true;l.externalPhase=LightPhase::Red;lights.push_back(l);}
        Entity car;car.id=g+1;car.center={18.+g*10,90};car.heading=0;car.length=2;car.width=1;cars.push_back(car);
    }
    auto regions=defaultSignalRegions(lights);need(signalGroupCount(regions)==64 && regions.back().group==63,"Linked training groups were collapsed");
    SignalWaitTracker tracker;tracker.update(lights,cars,regions,0);tracker.update(lights,cars,regions,1);
    auto state=tracker.snapshot();need(state.groups.size()==64 && trainingFeatures(state).size()==896,"Observation truncated above two groups");
    need(state.groups[63].wait.count==1 && state.totalWaitByGroup[63]==1 && state.groups[63].density>0,"Last group's queue, reward or density was lost");
    HoldSignalController controller;controller.begin(lights,regions,0,3600,1,.5,0,0);controller.update(lights,.5);controller.update(lights,1.5);double now=1.5;
    for(int group=1;group<64;++group){
        controller.request(group);controller.update(lights,now);
        now+=.5;controller.update(lights,now);for(const auto& l:lights)need(l.phase(now)==LightPhase::Red,"A group bypassed all-red Tr");
        now+=1;controller.update(lights,now);need(controller.greenGroup()==group,"A high group could not receive green");
        for(const auto& l:lights)need((l.phase(now)==LightPhase::Green)==(l.trGroup==group),"Multiple physical groups green together");
    }
    controller.stop(lights);
    HoldSignalController fair;fair.begin(lights,regions,0,3,1,.5,.2,0);std::vector<bool> served(64);
    for(int tick=0;tick<3000;++tick){fair.update(lights,tick*.1);if(fair.greenGroup()>=0)served[fair.greenGroup()]=true;}
    for(bool value:served)need(value,"Expired red deadlines starved a group or skipped its minimum green");fair.stop(lights);
    auto folder=std::filesystem::temp_directory_path()/("multi-group-training-"+std::to_string(std::random_device{}()));
    TrainingRecorder recorder;recorder.open(folder.u8string(),1,{}, {},60,1,.5,0,64);recorder.sample(state);auto next=state;next.time+=1;next.totalWaitByGroup[63]+=2;next.totalWait+=2;
    recorder.transition(state,63,next,false,false);recorder.transition(next,-1,next,true,false);recorder.close();
    std::ifstream input(folder/"transitions.jsonl");std::string text{std::istreambuf_iterator<char>(input),{}};
    need(text.find("\"schema\":3")!=std::string::npos && text.find("\"group_count\":64")!=std::string::npos && text.find("\"action\":63")!=std::string::npos && text.find("\"action\":64")!=std::string::npos,"Export omitted high-group actions or hold code");
    std::cout<<"64 training groups, 128 lights, full observations/rewards, exclusive Tr control and schema-3 export passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
