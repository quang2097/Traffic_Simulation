#include "traffic/TrainingData.hpp"
#include <cmath>
#include <iostream>
#include <set>
#include <stdexcept>
using namespace traffic;
void need(bool value,const char* why){if(!value)throw std::runtime_error(why);}
Simulation world(unsigned seed,const std::array<VehicleProfile,vehicleKindCount>& profiles,double limit=30){
    Simulation sim(Map(400,120,std::vector<Tile>(48000,Tile::Road)),seed);
    DirectedLane lane;lane.points={{20,60},{380,60}};lane.width=4;lane.speedLimit=limit;lane.entry=true;sim.setLanes({lane});
    for(int k=0;k<vehicleKindCount;++k)sim.setProfile(static_cast<VehicleKind>(k),profiles[k]);return sim;
}
int main(){try{
    auto base=vietnameseCityProfiles();for(auto& p:base)p.motion.speedStdDev=0;
    auto scaled=trainingSpeedProfiles(base,1.25);
    for(int k=0;k<vehicleKindCount;++k){auto sim=world(42,scaled);need(sim.spawnOnLane(0,static_cast<VehicleKind>(k)),"Speed fixture could not spawn");need(std::abs(sim.entities().back().desiredSpeed-base[k].motion.speedMean*1.25)<1e-9,"Actual vehicle ignored its configured speed");}
    need(base[0].motion.speedMean==4 && base[0].motion.speedStdDev==0,"Episode speed factor changed the base recipe");
    auto spread=base;spread[2].motion.speedStdDev=1;std::set<double> samples;
    for(unsigned seed=0;seed<30;++seed){auto a=world(seed,spread),b=world(seed,spread);need(a.spawnOnLane(0) && b.spawnOnLane(0),"Gaussian fixture could not spawn");const auto x=a.entities()[0].desiredSpeed;need(x==b.entities()[0].desiredSpeed && x>=.05 && x<=50,"Gaussian speed sampling was unseeded or unbounded");samples.insert(x);}
    need(samples.size()>1,"Nonzero speed standard deviation did not vary vehicles");
    auto fast=base;fast[2].motion.speedMean=20;auto limited=world(17,fast,8);need(limited.spawnOnLane(0),"Road-limit fixture could not spawn");
    for(int i=0;i<100;++i){limited.tick(.1);for(const auto& e:limited.entities())need(e.speed<=8.001,"Desired speed bypassed the posted road limit");}
    bool rejected=false;try{trainingSpeedProfiles(fast,3);}catch(const std::invalid_argument&){rejected=true;}need(rejected,"Out-of-range effective speed was silently changed");
    TrainingEpisodeSettings settings;settings.randomizeSpeedFactor=true;settings.minimumSpeedFactor=.8;settings.maximumSpeedFactor=1.2;TrainingEpisodeSequence a,b;a.begin(settings,42,10);b.begin(settings,42,10);
    std::set<double> factors;for(int i=0;i<30;++i){auto x=a.next(),y=b.next();need(x.speedFactor==y.speedFactor && x.speedFactor>=.8 && x.speedFactor<=1.2,"Episode speed factors were unseeded or unbounded");factors.insert(x.speedFactor);}need(factors.size()>1,"Episode speed factors did not vary");
    std::cout<<"Per-type actual sampling, seeded Gaussian variation, episode scaling and road limits passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
