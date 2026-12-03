#include "traffic/TrainingData.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <iterator>
#include <stdexcept>
using namespace traffic;
namespace {
void need(bool value,const char* why){if(!value)throw std::runtime_error(why);}
bool near(double a,double b){return std::abs(a-b)<1e-7;}
std::vector<TrafficLight> signals(){
    TrafficLight a;a.id=1;a.a={100,0};a.b={100,20};a.outDirection={1,0};
    a.externallyControlled=true;a.externalPhase=LightPhase::Red;
    auto b=a;b.id=2;b.a={0,100};b.b={20,100};b.outDirection={0,1};return {a,b};
}
void timers(){
    auto lights=signals();auto regions=defaultSignalRegions(lights);HoldSignalController c;
    c.begin(lights,regions,0,60,2,1,2,5);c.update(lights,1);c.update(lights,3);
    c.request(1);c.update(lights,4.9);need(near(c.greenCountdown(0,4.9),-1),"Tg bypassed minimum green");
    c.update(lights,5);need(c.greenGroup()==0 && near(c.greenCountdown(0,5),5),"Switch did not start a full Tg while green");
    TrainingSnapshot state;state.time=5;state.groups[0].phase=2;state.groups[1].phase=0;state.groups[1].visibleVehicles=3;c.annotate(state,true);
    need(state.actionMask==std::vector<int>({0,0,1}) && !state.decisionReady,"Training permitted an action during mandatory Tg");
    need(near(practicalFeatures(state)[6],5) && practicalFeatures(state)[5]<0,"Training Tg input does not match the enforced countdown");
    c.request(-1);c.update(lights,7);need(near(c.greenCountdown(0,7),3),"Hold restarted or cancelled Tg");
    c.request(0);c.update(lights,9.9);need(lights[0].phase(9.9)==LightPhase::Green,"Green ended before Tg");
    c.update(lights,10);need(lights[0].phase(10)==LightPhase::Yellow && !c.decisionReady(10),"Tg did not finish into yellow");
    c.request(0);c.update(lights,11);need(near(c.countdown(1,11),2),"Yellow did not finish into full Tr");
    state.time=11;state.groups[0].phase=state.groups[1].phase=0;c.annotate(state,true);
    need(state.actionMask==std::vector<int>({0,0,1}) && near(practicalFeatures(state)[8+5],2) && practicalFeatures(state)[6]<0,"Tr and Tg do not share the same hard training interlock");
    c.request(0);c.update(lights,12.9);need(c.greenGroup()==-1,"Conflicting green released during Tr");
    c.update(lights,13);need(c.greenGroup()==1,"Committed target was changed by an intervening request");c.stop(lights);
    c.begin(lights,regions,0,5,2,1,1,5);c.update(lights,1);c.update(lights,3);c.update(lights,6);
    need(c.forced() && near(c.greenCountdown(0,6),5),"Forced switch bypassed Tg");
    c.update(lights,14);need(lights[0].phase(14)==LightPhase::Yellow,"Coarse step skipped actual yellow");
    c.update(lights,15.7);need(near(c.countdown(1,15.7),2),"Coarse step shortened Tr");
    c.update(lights,17.6);need(c.greenGroup()==-1,"Coarse clearance released too soon");
    c.update(lights,17.7);need(c.greenGroup()==1,"Coarse clearance failed to finish");
}
void cameras(){
    auto lights=signals();auto regions=defaultSignalRegions(lights);QueueConfig q;q.horizon=50;
    Entity nearCar;nearCar.id=1;nearCar.center={95,10};nearCar.length=4;nearCar.width=2;
    Entity farCar=nearCar;farCar.id=2;farCar.center={20,10};
    SignalWaitTracker a,b;a.update(lights,{nearCar},regions,0,q);b.update(lights,{nearCar,farCar},regions,0,q);
    a.update(lights,{nearCar},regions,1,q);b.update(lights,{nearCar,farCar},regions,1,q);
    need(practicalFeatures(a.snapshot())==practicalFeatures(b.snapshot()),"Vehicles outside the camera leaked into practical observations");
    auto next=nearCar;next.id=3;next.center={60,10};next.speed=3;
    a.update(lights,{nearCar,next},regions,2,q);auto state=a.snapshot();
    need(state.groups[0].visibleVehicles==2 && near(state.groups[0].flowRate,1./15),"Visible moving arrival flow was not measured");
    need(near(state.observedDelay,2),"Camera stopped-vehicle delay is wrong");
    state.groups[0].wait={999,999,999,999,999};state.groups[0].redAge=999;state.groups[0].category=3;
    auto values=practicalFeatures(state);need(values.size()==16 && near(values[1],2) && near(values[7],1./15),"Practical schema included diagnostic wait histories");
    a.update(lights,{nearCar,next},regions,17,q);need(near(a.snapshot().groups[0].flowRate,0),"Arrival flow window never expired");
}
}
int main(){try{timers();cameras();std::cout<<"Tg commitment, minimum green, forced/coarse switches, full Tr, camera-only inputs and rolling flow passed\n";}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
