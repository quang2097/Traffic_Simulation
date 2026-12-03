#include "traffic/SimulationTesting.hpp"
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
using namespace traffic;
namespace {
void require(bool value,const char* message){if(!value)throw std::runtime_error(message);}
template<class F> void rejects(F action){bool rejected=false;try{action();}catch(const std::invalid_argument&){rejected=true;}require(rejected,"Invalid test configuration accepted");}
void compare(const ProportionalTestDemand& a,const ProportionalTestDemand& b){
    require(a.peak()==b.peak() && a.offered()==b.offered(),"Seeded demand changed with polling/consumption");
    for(std::size_t i=0;i<a.sources().size();++i){const auto& x=a.sources()[i];const auto& y=b.sources()[i];require(x.node==y.node && x.rate==y.rate && x.offered==y.offered && x.nextArrival==y.nextArrival,"Per-node arrival stream changed");}
}
}
int main(){try{
    SimulationTestConfig config;config.controller=TestController::Paired;config.repeats=3;config.seed=91;
    auto plan=simulationTestPlan(config);require(plan.size()==6,"Paired batch size wrong");
    for(int i=0;i<3;++i)require(plan[i*2].controller==TestController::Fixed && plan[i*2+1].controller==TestController::RL && plan[i*2].seed==91+i && plan[i*2+1].seed==91+i,"Pairs do not share seeds");
    config.incrementSeed=false;plan=simulationTestPlan(config);for(auto trial:plan)require(trial.seed==91,"Repeated seed changed");
    config.duration=3;config.completedTarget=7;
    require(config.stopReason(3,0)=="Time limit" && config.stopReason(2,8).empty() && std::abs(config.step(2.9,.2)-.1)<1e-12,"Time stop/clamp failed");
    config.stop=TestStop::Completed;require(config.stopReason(50,6).empty() && config.stopReason(1,7)=="Completed vehicle target" && config.step(50,.1)==.1,"Completion stop failed");
    config.stop=TestStop::Either;require(!config.stopReason(3,0).empty() && !config.stopReason(0,7).empty(),"Either stop failed");
    config.peakMinimum=2;config.peakMaximum=2;config.rateInterval=.5;
    ProportionalTestDemand fixed;fixed.begin({{0,2},{1,4},{2,0}},config,91);require(fixed.sources()[0].rate==1 && fixed.sources()[1].rate==2 && fixed.sources()[2].rate==0,"Authored rate ratio changed");
    config.peakMinimum=.2;config.peakMaximum=9;
    ProportionalTestDemand fine,coarse;fine.begin({{0,2},{1,4},{2,0}},config,91);coarse.begin({{2,0},{1,4},{0,2}},config,91);
    for(int step=0;step<=1000;++step){fine.update(step*.01);for(int node=0;node<3;++node)while(fine.due(node)){};require(fine.peak()>=.2 && fine.peak()<=9 && fine.sources()[0].rate==fine.peak()*.5 && fine.sources()[1].rate==fine.peak(),"Random demand broke node proportions");}
    coarse.update(10);compare(fine,coarse);require(coarse.sources()[2].offered==0 && coarse.offered()>0,"Zero rate or offered arrivals wrong");
    ProportionalTestDemand different;different.begin({{0,2},{1,4},{2,0}},config,92);different.update(10);require(different.peak()!=fine.peak(),"Seed does not affect demand");
    rejects([&]{fine.update(9);});rejects([&]{coarse.begin({{0,0}},config,91);});rejects([&]{coarse.begin({{0,1},{0,2}},config,91);});
    config.peakMaximum=-1;rejects([&]{config.validate();});config.peakMaximum=9;config.maximumVehicles=0;rejects([&]{config.validate();});config.maximumVehicles=2;
    config.seed=std::numeric_limits<int>::max();config.repeats=1;config.incrementSeed=true;config.validate();config.repeats=2;rejects([&]{config.validate();});
    std::cout<<"Simulation test demand and stopping checks passed\n";return 0;
}catch(const std::exception& error){std::cerr<<error.what()<<'\n';return 1;}}
