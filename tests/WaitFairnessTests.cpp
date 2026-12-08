#include "traffic/TrainingData.hpp"
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numeric>
#include <stdexcept>
using namespace traffic;
void need(bool value,const char* why){if(!value)throw std::runtime_error(why);}
bool near(double a,double b){return std::abs(a-b)<1e-6;}
std::vector<TrafficLight> signals(){
    TrafficLight a;a.id=1;a.a={100,0};a.b={100,20};a.outDirection={1,0};a.externallyControlled=true;a.externalPhase=LightPhase::Red;
    auto b=a;b.id=2;b.a={100,40};b.b={100,60};return {a,b};
}
Entity actor(std::uint64_t id,double y){Entity e;e.id=id;e.center={95,y};e.length=4;e.width=2;e.speed=0;return e;}
int main(){try{
    auto lights=signals();auto regions=defaultSignalRegions(lights);regions[1].group=1;SignalWaitTracker tracker;
    auto car=actor(1,10),other=actor(2,50);tracker.update(lights,{car,other},regions,0);
    car.signalStopSeconds=60;other.signalStopSeconds=20;tracker.update(lights,{car,other},regions,60);
    need(tracker.snapshot().maxWaitPenalty==0 && tracker.snapshot().currentMaxStop==60,"Penalty began below its built-in threshold");
    car.signalStopSeconds=120;other.signalStopSeconds=80;tracker.update(lights,{car,other},regions,120);auto state=tracker.snapshot();
    need(near(state.maxWaitPenalty,20) && near(maxWaitPenaltyRate(120),1),"Maximum-wait penalty is not integrated over simulated time");
    car.signalStopSeconds=150;other.signalStopSeconds=110;tracker.update(lights,{car,other},regions,150);auto next=tracker.snapshot();
    need(near(next.maxWaitPenalty,67.5) && maxWaitPenaltyRate(180)>maxWaitPenaltyRate(120),"Longer waits do not increase the penalty");
    SignalWaitTracker fine;car.signalStopSeconds=0;fine.update(lights,{car},regions,0);
    for(int i=1;i<=1200;++i){car.signalStopSeconds=i*.1;fine.update(lights,{car},regions,i*.1);}
    need(near(fine.snapshot().maxWaitPenalty,state.maxWaitPenalty),"Penalty depends on observation step size");
    const double paid=fine.snapshot().maxWaitPenalty;car.signalStopSeconds=120.-1e-8;fine.update(lights,{car},regions,120.+1e-8);
    need(fine.snapshot().maxWaitPenalty>=paid,"Tiny maximum-wait drops refunded past penalties");
    car.center.x=99;car.signalStopSeconds=0;tracker.update(lights,{car,other},regions,150);
    need(tracker.snapshot().currentMaxStop==110,"Crossing vehicle kept the historic maximum active");
    tracker.update(lights,{},regions,150);need(tracker.snapshot().currentMaxStop==0 && near(tracker.snapshot().maxWaitPenalty,67.5),"Current maximum failed to drop or erased reward history");
    lights[0].externalPhase=LightPhase::Green;tracker.update(lights,{},regions,151);
    need(tracker.snapshot().groups[0].sinceGreen==0 && tracker.snapshot().groups[0].lastGreenAt==151,"Group green did not reset its service clock");
    tracker.update(lights,{},regions,160);need(tracker.snapshot().groups[0].sinceGreen==9,"Clock is not elapsed time since green started");
    lights[0].externalPhase=LightPhase::Yellow;tracker.update(lights,{},regions,161);
    lights[0].externalPhase=LightPhase::Red;lights[1].externalPhase=LightPhase::Green;tracker.update(lights,{},regions,170);
    need(tracker.snapshot().groups[0].sinceGreen==19 && tracker.snapshot().groups[1].sinceGreen==0,"Another group reset the wrong green clock");
    lights[0].externalPhase=LightPhase::Green;tracker.update(lights,{},regions,180);need(tracker.snapshot().groups[0].sinceGreen==0,"Second green failed to reset the clock");
    auto folder=std::filesystem::temp_directory_path()/("wait-fairness-"+std::to_string(std::random_device{}()));
    TrainingOptions options;options.practical=options.cameraTiming=options.greenHistory=true;options.cameras=regions;
    options.rewardProfile=RewardProfile::MaxWaitV1;options.switchPenalty=.5;
    TrainingRecorder recorder;recorder.open(folder.u8string(),42,{}, {},0,8,3,0,2,options);
    state.actionMask=next.actionMask={0,0,1};next.switches=1;
    const double expected=-(next.observedDelay-state.observedDelay)-47.5-.5;
    need(near(recorder.reward(state,next),expected),"Reward omitted excessive-wait cost");
    auto rewards=recorder.rewards(state,next);need(near(std::accumulate(rewards.begin(),rewards.end(),0.),expected),"Group rewards duplicate or omit the joint penalty");
    need(cameraClassificationFeatures(state,regions,true,true).size()==14 && classificationFeatures(state,true).size()==12,"New observation widths are incorrect");
    recorder.transition(state,-1,next,true,false);recorder.close();
    std::ifstream input(folder/"transitions.jsonl");std::string line;std::getline(input,line);
    need(line.find("\"schema\":8")!=std::string::npos && line.find("\"max_wait_penalty_delta\":47.5")!=std::string::npos,"Dataset omitted fairness version/cost");
    input.close();
    // One waiting vehicle must incur urgency immediately, independently of queue size.
    SignalWaitTracker single;car=actor(1,10);single.update(lights,{car},regions,0);auto start=single.snapshot();
    car.signalStopSeconds=5;single.update(lights,{car},regions,5);auto five=single.snapshot();
    need(near(five.currentMeanStop,5) && near(five.meanWaitPenalty,1.25) && near(five.maxStopPenalty,125./300),"Single-vehicle wait costs did not start immediately");
    car.signalStopSeconds=10;single.update(lights,{car},regions,10);auto ten=single.snapshot();
    need(near(ten.meanWaitPenalty,5) && near(ten.maxStopPenalty,1000./300),"Mean/maximum costs are not integrated over simulated time");
    TrainingOptions adaptive;adaptive.practical=adaptive.greenHistory=true;
    TrainingRecorder urgent;urgent.open((folder/"adaptive").u8string(),43,{}, {},0,8,3,0,2,adaptive);
    auto switched=ten;switched.switches=1;
    need(near(urgent.reward(start,ten),urgent.reward(start,switched)),"Default delay objective still charges an extra switch cost");
    need(urgent.reward(five,ten)<urgent.reward(start,five),"A longer single-vehicle wait does not become more costly");
    auto joint=urgent.rewards(start,ten);need(near(std::accumulate(joint.begin(),joint.end(),0.),urgent.reward(start,ten)),"Adaptive group rewards disagree with joint reward");
    urgent.close();
    SignalWaitTracker precise;car.signalStopSeconds=0;precise.update(lights,{car},regions,0);
    for(int i=1;i<=100;++i){car.signalStopSeconds=i*.1;precise.update(lights,{car},regions,i*.1);}
    need(near(precise.snapshot().meanWaitPenalty,ten.meanWaitPenalty) && near(precise.snapshot().maxStopPenalty,ten.maxStopPenalty),"Adaptive reward changes with sampling frequency");
    precise.reset();precise.update(lights,{},regions,0);need(precise.snapshot().meanWaitPenalty==0 && precise.snapshot().maxStopPenalty==0,"Adaptive episode retained old penalties");
    std::filesystem::remove_all(folder);tracker.reset();tracker.update(lights,{},regions,0);
    need(tracker.snapshot().maxWaitPenalty==0 && tracker.snapshot().currentMaxStop==0 && tracker.snapshot().groups[0].sinceGreen==0,"New episode inherited fairness history");
    std::cout<<"Current maximum, integrated long-wait reward, independent green clocks and schema 8 passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
