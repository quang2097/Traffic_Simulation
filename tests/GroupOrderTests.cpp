#include "traffic/TrainingData.hpp"
#include <iostream>
#include <stdexcept>
using namespace traffic;
namespace {
void need(bool value,const char* reason){if(!value)throw std::runtime_error(reason);}
struct Junction {
    std::vector<TrafficLight> lights;
    std::vector<SignalRegion> regions;
    HoldSignalController control;
    double now=4;
    Junction(GroupOrder order,std::vector<int> groups={0,1,2,3},double maxRed=0){
        for(int g:groups){TrafficLight l;l.id=lights.size()+1;l.a={double(l.id*10),0};l.b={double(l.id*10),3};l.outDirection={1,0};l.externallyControlled=true;l.externalPhase=LightPhase::Red;lights.push_back(l);regions.push_back({l.id,g,30,0});}
        control.begin(lights,regions,0,maxRed,2,1,1,3,order);control.update(lights,1);control.update(lights,3);control.update(lights,now);
    }
    TrainingSnapshot snapshot(){
        TrainingSnapshot s;s.time=now;s.groups.resize(signalGroupCount(regions));
        for(std::size_t i=0;i<lights.size();++i){auto& q=s.groups[regions[i].group];auto phase=lights[i].phase(now);q.phase=phase==LightPhase::Red?0:phase==LightPhase::Yellow?1:2;q.category=2;}
        control.annotate(s,true,true);return s;
    }
    void change(int target){
        int original=control.greenGroup();control.request(target);control.update(lights,now);
        need(control.greenGroup()==original && control.greenCountdown(original,now)==3,"Switch skipped full green Tg");
        auto locked=snapshot();need(locked.actionMask.back()==1,"Hold disappeared during Tg");for(std::size_t i=0;i+1<locked.actionMask.size();++i)need(!locked.actionMask[i],"Switch allowed during Tg");
        control.request(0);control.update(lights,now+3);need(control.greenGroup()==-1,"Yellow skipped");
        control.update(lights,now+4);need(control.countdown(target,now+4)==2,"Full Tr skipped");
        control.update(lights,now+5.9);need(control.greenGroup()==-1,"Green released before Tr expired");
        control.update(lights,now+6);need(control.greenGroup()==target,"Committed target changed");
        now+=7;control.update(lights,now);int greens=0;for(auto& l:lights)greens+=l.phase(now)==LightPhase::Green;need(greens==1,"Multiple groups became green");
    }
};
}
int main(){try{
    Junction free(GroupOrder::Free);need(free.snapshot().actionMask==std::vector<int>({0,1,1,1,1}),"Free order does not expose every queued red group");
    for(int g:{2,1,2,0})free.change(g);
    Junction fixed(GroupOrder::Fixed);need(fixed.snapshot().actionMask==std::vector<int>({0,1,0,0,1}),"Fixed order permits skipping groups");
    fixed.control.request(3);fixed.control.update(fixed.lights,fixed.now);need(fixed.control.greenGroup()==0 && fixed.control.greenCountdown(0,fixed.now)<0,"Illegal fixed request executed");
    auto empty=fixed.snapshot();empty.groups[1].category=0;fixed.control.annotate(empty,true,true);need(empty.actionMask==std::vector<int>({0,0,0,0,1}),"Empty next group became voluntarily selectable");
    for(int g:{1,2,3,0,1})fixed.change(g);
    Junction sparse(GroupOrder::Fixed,{0,2,5});need(sparse.snapshot().actionMask==std::vector<int>({0,0,1,0,0,0,1}),"Fixed order did not skip unused group indices");for(int g:{2,5,0})sparse.change(g);
    Junction forced(GroupOrder::Fixed,{0,1,2,3},5);forced.now=6;forced.control.update(forced.lights,6);need(forced.control.forced(),"Maximum red no longer forces relief");forced.control.update(forced.lights,9);forced.control.update(forced.lights,10);forced.control.update(forced.lights,12);need(forced.control.greenGroup()==1,"Fixed maximum-red relief broke cyclic order");
    std::cout<<"Free jumps, fixed rotation/wraparound, sparse groups, empty queues, timer locks and forced relief passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
