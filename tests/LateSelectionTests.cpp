#include "traffic/TrainingData.hpp"
#include <cmath>
#include <filesystem>
#include <iostream>
#include <numeric>
#include <stdexcept>
using namespace traffic;
void need(bool ok,const char* message){if(!ok)throw std::runtime_error(message);}
std::vector<TrafficLight> signals(){std::vector<TrafficLight> result;for(int g=0;g<3;++g){TrafficLight l;l.id=g+1;l.a={100.,g*30.};l.b={100.,g*30.+20};l.outDirection={1,0};result.push_back(l);}return result;}
TrainingSnapshot observe(const HoldSignalController& controller,const std::vector<TrafficLight>& lights,double now,std::vector<int> queues){
    TrainingSnapshot s;s.time=now;s.groups.resize(3);s.totalWaitByGroup.resize(3);s.observedDelayByGroup.resize(3);
    for(int g=0;g<3;++g){s.groups[g].phase=lights[g].phase(now)==LightPhase::Green?2:lights[g].phase(now)==LightPhase::Yellow?1:0;s.groups[g].category=queues[g];}
    controller.annotate(s,true,true);return s;
}
int main(){try{
    auto lights=signals();auto regions=defaultSignalRegions(lights);for(int g=0;g<3;++g)regions[g].group=g;
    HoldSignalController controller;controller.begin(lights,regions,0,0,2,1,1,3,GroupOrder::Free,true);
    controller.update(lights,1);controller.update(lights,3);
    auto state=observe(controller,lights,3,{0,1,2});need(state.selectingGreen && state.actionMask==std::vector<int>({0,1,1,0}),"Clearance did not expose a fresh, non-hold phase choice");
    controller.request(2);controller.update(lights,3);need(controller.greenGroup()==2,"Fresh startup choice did not select the requested group");
    controller.update(lights,4);controller.request(1);controller.update(lights,4);
    need(controller.greenCountdown(2,4)==3,"Switch skipped Tg");controller.request(0);controller.update(lights,6.99);need(controller.greenGroup()==2,"A new request cancelled the committed safety sequence");
    controller.update(lights,7);need(lights[2].phase(7)==LightPhase::Yellow,"Full Tg did not precede yellow");
    controller.update(lights,8);controller.update(lights,9.99);need(!controller.selectingGreen() && controller.greenGroup()<0,"Tr was shortened");
    controller.update(lights,10);state=observe(controller,lights,10,{1,0,0});need(state.actionMask==std::vector<int>({1,0,0,0}),"Pending destination was used instead of current demand");
    controller.request(0);controller.update(lights,10);need(controller.greenGroup()==0 && !controller.decisionReady(10.5),"Reselection did not restart minimum green");
    state=observe(controller,lights,11,{0,0,0});need(state.switches==1,"Changing the pending destination counted as another switch");
    controller.stop(lights);lights=signals();HoldSignalController fixed;fixed.begin(lights,regions,0,0,2,1,1,3,GroupOrder::Fixed,true);
    fixed.update(lights,1);fixed.update(lights,3);fixed.update(lights,4);fixed.request(1);fixed.update(lights,4);fixed.update(lights,7);fixed.update(lights,8);fixed.update(lights,10);
    need(fixed.greenGroup()==1 && !fixed.selectingGreen(),"Late selection changed fixed order");
    lights=signals();HoldSignalController deadline;deadline.begin(lights,regions,0,5,2,1,1,3,GroupOrder::Free,true);
    deadline.update(lights,1);deadline.update(lights,3);deadline.request(0);deadline.update(lights,3);deadline.update(lights,4);deadline.request(2);deadline.update(lights,4);deadline.update(lights,7);deadline.update(lights,8);deadline.update(lights,10);
    need(deadline.greenGroup()==1 && deadline.forced() && !deadline.selectingGreen(),"Late selection bypassed maximum-red service");
    // Mean dilution cannot alter v3 costs; dense traces retain all physical delay.
    auto folder=std::filesystem::temp_directory_path()/("late-reward-"+std::to_string(std::random_device{}()));
    TrainingOptions options;options.practical=options.greenHistory=true;options.rewardProfile=RewardProfile::SumMaxWaitV3;
    TrainingRecorder recorder;recorder.open(folder.u8string(),42,{}, {},0,2,1,0,2,options);
    TrainingSnapshot a;a.actionMask={0,0,1};a.groups[0].phase=2;auto b=a;recorder.accrue(a);
    for(int i=1;i<=200;++i){b.time=i*.1;b.observedDelay=b.time;b.maxStopPenalty=std::pow(b.time,3)/300.;b.currentMeanStop=b.time;b.meanWaitPenalty=100000;recorder.accrue(b);}
    auto diluted=b;diluted.currentMeanStop=.01;diluted.meanWaitPenalty=0;
    need(std::abs(recorder.reward(a,b)-recorder.reward(a,diluted))<1e-8,"Mean wait dilution still changes the reward");
    recorder.transition(a,-1,b,true,false);need(recorder.lastRewardTrace().size()==200,"Physical substep costs were collapsed before discounting");
    double paid=0,duration=0;for(auto& part:recorder.lastRewardTrace()){paid+=part.cost;duration+=part.duration;}
    need(std::abs(paid+recorder.reward(a,b))<1e-7 && std::abs(duration-20)<1e-7,"Trace lost waiting cost or elapsed time");
    recorder.close();std::filesystem::remove_all(folder);
    std::cout<<"Late queue selection, full timers, fixed order, deadlines and undiluted cost traces passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
