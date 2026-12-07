#include "traffic/PolicyRuntime.hpp"
#include <chrono>
#include <iostream>
#include <stdexcept>
#include <thread>
using namespace traffic;
PolicyReply wait(PolicyRuntime& runtime){
    const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(30);PolicyReply reply;
    while(!runtime.poll(reply)){if(std::chrono::steady_clock::now()>until)throw std::runtime_error("Policy timeout");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
    if(reply.kind==PolicyReply::Error)throw std::runtime_error(reply.message);return reply;
}
int main(int argc,char** argv){try{
    if(argc<5 || argc>8)throw std::runtime_error("Expected python, worker, weights and group count");
    int groups=std::stoi(argv[4]);PolicyRuntime runtime;runtime.load(argv[1],argv[2],argv[3],"Auto");auto ready=wait(runtime);
    if(!runtime.groupedSchema() || runtime.groupCount()!=groups || ready.tg!=5)throw std::runtime_error("Lost practical schema/timer/group metadata");
    if(argc>=6){int features=std::stoi(argv[5]);if((features==14)!=runtime.legacyGroupSchema() || (features==4 || features==5 || features==6)!=runtime.classificationSchema())throw std::runtime_error("Lost notebook feature layout");}
    const int expected=argc>=7?std::stoi(argv[6]):groups-1;
    if(argc==8 && groupOrderName(ready.groupOrder)!=std::string(argv[7]))throw std::runtime_error("Lost policy group order");
    const int target=expected<0?groups-1:expected;
    TrainingSnapshot state;state.groups.resize(groups);state.actionMask.assign(groups+1,0);state.actionMask.back()=1;state.actionMask[target]=1;
    for(auto& g:state.groups)g.phase=0;
    state.groups[0].phase=2;state.groups[0].phaseAge=6;state.groups[target].category=3;
    for(const auto& camera:ready.cameras)state.lights[camera.lightId].category=camera.group==target?3:0;
    runtime.requestPractical(state);auto action=wait(runtime);
    if(action.requests.size()!=static_cast<std::size_t>(groups) || [&](){for(int g=0;g<groups;++g)if(action.requests[g]!=(g==expected?1:0))return true;return false;}())throw std::runtime_error("Lost multi-group action");
    state.actionMask[target]=0;runtime.requestPractical(state);action=wait(runtime);
    for(int request:action.requests)if(request)throw std::runtime_error("Locked-state mask allowed a switch");
    runtime.shutdown();std::cout<<"Practical metadata, multi-group inference and locked-action masks passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
