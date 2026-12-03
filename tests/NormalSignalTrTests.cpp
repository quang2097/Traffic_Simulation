#include "traffic/Simulation.hpp"
#include "traffic/TrainingData.hpp"
#include "traffic/SignalLearning.hpp"
#include "traffic/NodeGraph.hpp"
#include "traffic/SumoBackend.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
using namespace traffic;
void need(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
bool near(double a,double b){return std::abs(a-b)<1e-6;}
TrafficLight light(int id,int group){TrafficLight l;l.id=id;l.a={30.+id*10,40};l.b={30.+id*10,60};l.outDirection={1,0};l.greenSeconds=group?12:10;l.yellowSeconds=3;l.trSeconds=20;l.trJunction=1;l.trGroup=group;return l;}
Simulation scene(){Simulation s(Map(200,100,std::vector<Tile>(20000,Tile::Road)),42);s.setCollisionWorkers(1);s.setStuckVehicleSettings({false,30,false,60});s.setTrafficRecoverySettings({false,1,25});return s;}
void manyGroups(){
    for(const auto& groups:std::vector<std::vector<int>>{{0},{0,1,2},{0,1,2,3},{0,1,2,3,4,5},{0,2,8,maximumSignalGroups-1}}){
        auto s=scene();std::vector<TrafficLight> lights;double cycle=0;
        for(int g:groups){auto l=light(static_cast<int>(lights.size()+1),g);l.greenSeconds=2+g*.1;l.yellowSeconds=.5;l.trSeconds=1;lights.push_back(l);cycle+=l.greenSeconds+l.yellowSeconds+l.trSeconds;}
        auto parallel=lights.back();parallel.id=20;parallel.a.x=parallel.b.x=180;lights.push_back(parallel);
        s.setTrafficLights(lights);lights=s.trafficLights();need(near(lights[0].normalTr.cycle,cycle),"Multi-group cycle includes empty groups or omits phases");
        double start=lights[0].normalTr.epoch+lights[0].normalTr.guard;
        for(std::size_t g=0;g<groups.size();++g){
            double clearance=start+.5,green=start+1+lights[g].greenSeconds*.5,yellow=start+1+lights[g].greenSeconds+.25;
            for(const auto& l:lights){
                need(l.phase(clearance)==LightPhase::Red && near(l.trRemaining(clearance),.5),"A linked group bypassed all-red clearance");
                need((l.phase(green)==LightPhase::Green)==(l.trGroup==groups[g]),"Wrong group active in the multi-group schedule");
                need((l.phase(yellow)==LightPhase::Yellow)==(l.trGroup==groups[g]),"Wrong group yellow in the multi-group schedule");
                need(l.phase(green)==l.phase(green+cycle),"Multi-group cycle did not repeat");
            }
            start+=1+lights[g].greenSeconds+.5;
        }
        auto epoch=lights[0].normalTr.epoch;std::reverse(lights.begin(),lights.end());s.setTrafficLights(lights);
        need(s.trafficLights()[0].normalTr.epoch==epoch,"Reordering many groups reset the cycle");
        auto file=std::filesystem::temp_directory_path()/("many-groups-"+std::to_string(std::random_device{}())+".signals");
        s.saveTrafficLights(file.u8string());auto restored=scene();restored.loadTrafficLights(file.u8string());std::filesystem::remove(file);
        need(restored.trafficLights()[0].trGroup==groups.back() && near(restored.trafficLights()[0].normalTr.cycle,cycle),"Extra groups did not survive save/load");
        auto invalid=lights;invalid[0].trGroup=maximumSignalGroups;bool rejected=false;try{s.setTrafficLights(invalid);}catch(const std::invalid_argument&){rejected=true;}need(rejected,"Out-of-range group accepted");
    }
}
void fourGroupRotation(){
    auto s=scene();std::vector<TrafficLight> lights;
    for(int group=0;group<4;++group)for(int member=0;member<2;++member){
        auto l=light(group*2+member+1,group);l.greenSeconds=6;l.yellowSeconds=2;l.trSeconds=3;l.offsetSeconds=group*13+member*7;lights.push_back(l);
    }
    s.setTrafficLights(lights);lights=s.trafficLights();double start=lights[0].normalTr.guard;
    need(near(lights[0].normalTr.cycle,44),"Four-group fixed cycle has the wrong duration");
    for(int group=0;group<4;++group){
        double green=start+group*11+3,red=green+8;
        for(const auto& l:lights){
            need(l.phase(green-.001)==LightPhase::Red,"Next group became green before Tr finished");
            need(l.phase(green)==(l.trGroup==group?LightPhase::Green:LightPhase::Red),"Fixed rotation did not select exactly one group");
            need(l.phase(green+6)==(l.trGroup==group?LightPhase::Yellow:LightPhase::Red),"Yellow overlapped another group's turn");
            need(l.phase(red)==LightPhase::Red && near(l.trRemaining(red),3),"Tr did not begin when the outgoing group turned red");
        }
    }
    for(int step=0;step<3*44*40;++step){double t=start+step*.025;int active=-1;
        for(const auto& l:lights)if(l.phase(t)!=LightPhase::Red){need(active<0 || active==l.trGroup,"Two groups active together");active=l.trGroup;}
        for(int group=0;group<4;++group)need(lights[group*2].phase(t)==lights[group*2+1].phase(t),"Multiple lights in a group switched at different times");
    }
}
void fourGroupTgRotation(){
    auto s=scene();std::vector<TrafficLight> lights;
    for(int g=0;g<4;++g)for(int member=0;member<2;++member){auto l=light(g*2+member+1,g);l.greenSeconds=6;l.tgSeconds=5;l.yellowSeconds=2;l.trSeconds=3;lights.push_back(l);}
    s.setTrafficLights(lights);lights=s.trafficLights();const double start=lights[0].normalTr.epoch+lights[0].normalTr.guard;
    need(near(lights[0].normalTr.cycle,64),"Fixed rotation omitted mandatory Tg");
    for(int g=0;g<4;++g){const double green=start+g*16+3,tg=green+6,yellow=tg+5,clearance=yellow+2;
        for(const auto& l:lights){
            need(l.tgRemaining(tg-.001)<0,"Tg started before base green finished");
            if(l.trGroup==g){need(l.phase(tg)==LightPhase::Green && near(l.tgRemaining(tg),5),"Tg did not keep the active group green for five seconds");need(l.phase(yellow-.001)==LightPhase::Green,"Fixed rotation shortened Tg");}
            else need(l.phase(tg)==LightPhase::Red && l.tgRemaining(tg)<0,"Another group became active during Tg");
            need((l.phase(yellow)==LightPhase::Yellow)==(l.trGroup==g),"Yellow did not follow the full Tg");
            need(l.phase(clearance)==LightPhase::Red && near(l.trRemaining(clearance),3),"Full Tr did not follow Tg and yellow");
        }
    }
    for(int i=0;i<3*64*40;++i){const double t=start+i*.025;int active=-1;
        for(const auto& l:lights)if(l.phase(t)!=LightPhase::Red){need(active<0 || active==l.trGroup,"Tg caused conflicting groups");active=l.trGroup;}
    }
    s.tick(4);auto epoch=s.trafficLights()[0].normalTr.epoch;s.setTrafficLights(s.trafficLights());need(s.trafficLights()[0].normalTr.epoch==epoch,"Routine updates restarted Tg rotation");
    const auto file=std::filesystem::temp_directory_path()/("fixed-tg-"+std::to_string(std::random_device{}())+".signals");
    s.saveTrafficLights(file.u8string());auto restored=scene();restored.loadTrafficLights(file.u8string());std::filesystem::remove(file);
    for(const auto& l:restored.trafficLights())need(near(l.tgSeconds,5) && near(l.normalTr.cycle,64),"Fixed Tg was lost on save/load");
    auto invalid=lights;invalid[0].tgSeconds=121;bool rejected=false;try{s.setTrafficLights(invalid);}catch(const std::invalid_argument&){rejected=true;}need(rejected,"Out-of-range Tg accepted");
}
void nativeTests(){
    auto s=scene();auto a=light(1,0),b=light(2,1),c=light(3,0),unrelated=light(4,0);unrelated.trSeconds=0;unrelated.greenSeconds=1000;
    s.setTrafficLights({a,b,c,unrelated});auto ls=s.trafficLights();
    need(near(ls[0].normalTr.cycle,68) && near(ls[0].normalTr.guard,3),"Shared cycle did not include two full Tr intervals");
    for(int step=0;step<4000;++step){double t=step*.05;auto p=ls[0].phase(t),q=ls[1].phase(t);
        need(!(p==LightPhase::Green && q==LightPhase::Green),"Normal groups were green together");
        need(p==ls[2].phase(t),"Linked parallel lights lost synchronization");
        if(ls[0].trRemaining(t)>=0)need(p==LightPhase::Red && q==LightPhase::Red,"Shared Tr was not all red");
        need(ls[3].phase(t)==LightPhase::Green,"Shared Tr affected an unrelated light");
    }
    need(near(ls[0].trRemaining(3),20) && near(ls[0].trRemaining(22),1),"Shared Tr countdown is wrong");
    need(ls[0].phase(22.999)==LightPhase::Red && ls[0].phase(23)==LightPhase::Green,"First green skipped startup yellow or Tr");
    need(ls[1].phase(55.999)==LightPhase::Red && ls[1].phase(56)==LightPhase::Green,"Second group skipped Tr");
    s.tick(5);auto epoch=s.trafficLights()[0].normalTr.epoch;s.setTrafficLights(s.trafficLights());
    need(s.trafficLights()[0].normalTr.epoch==epoch && near(s.trafficLights()[0].trRemaining(5),18),"Routine signal updates restarted Tr");
    auto reordered=s.trafficLights();std::swap(reordered[0],reordered[1]);s.setTrafficLights(reordered);need(s.trafficLights()[0].normalTr.epoch==epoch,"Reordering lights restarted the shared clock");
    auto regions=defaultSignalRegions(ls);regions[0].group=0;regions[1].group=1;regions[2].group=0;regions[3].group=0;
    auto controlled=ls;HoldSignalController hold;hold.begin(controlled,regions,5,60,2,1,1);s.setTrafficLights(controlled);hold.update(controlled,6);s.setTrafficLights(controlled);hold.update(controlled,8);s.setTrafficLights(controlled);
    need(!s.trafficLights()[0].normalTr.active && s.trafficLights()[0].phase(8)==LightPhase::Green,"Normal Tr was added on top of RL hold clearance");
    hold.stop(controlled);s.setTrafficLights(controlled);need(s.trafficLights()[0].normalTr.active,"Stopping hold control did not restore normal Tr");
    controlled=s.trafficLights();SignalTimingController density;density.begin(controlled,regions,5,3,1);s.setTrafficLights(controlled);density.queue({10,12});density.update(controlled,9);s.setTrafficLights(controlled);
    need(!s.trafficLights()[0].normalTr.active,"Normal Tr interfered with density policy timing");density.stop(controlled);s.setTrafficLights(controlled);need(s.trafficLights()[0].normalTr.active && !s.trafficLights()[0].suspendNormalTr,"Stopping density control did not restore normal Tr");
    auto file=std::filesystem::temp_directory_path()/("normal-tr-"+std::to_string(std::random_device{}())+".signals");s.saveTrafficLights(file.u8string());auto restored=scene();restored.loadTrafficLights(file.u8string());std::filesystem::remove(file);
    need(restored.trafficLights()[0].trSeconds==20 && restored.trafficLights()[0].trJunction==1 && restored.trafficLights()[0].normalTr.active,"Normal Tr did not survive save/load");
    Simulation legacy(Map(500,500,std::vector<Tile>(250000,Tile::Road)),42);legacy.loadTrafficLights(std::string(TRAFFIC_TEST_ROOT)+"/tests/fixtures/directional-signals/custom-map.png.signals");for(const auto& l:legacy.trafficLights())need(l.trSeconds==0 && !l.normalTr.active,"Old maps enabled shared Tr automatically");
    auto traffic=scene();a=light(1,0);a.a={30,40};a.b={30,60};a.permissive=true;a.allowedA={45,40};a.allowedB={45,60};traffic.setTrafficLights({a});traffic.setProfile(VehicleKind::Car,{{2,0},{1,0},{.5,0},{4,0,3,0},1});
    auto route=traffic.routingSettings();route.rtsStyle=route.spreadAtSignals=route.refreshMovingRoutes=false;traffic.setRoutingSettings(route);traffic.tick(5);
    need(traffic.spawnAt({24,50},{70,50},VehicleKind::Car,0),"Tr vehicle spawn failed");need(!traffic.routePermitsRed(traffic.entities().front(),traffic.trafficLights().front()),"Permissive OUT bypassed shared Tr");
    traffic.tick(10);traffic.tick(7.9);need(traffic.entities().front().center.x+1<30+1e-5,"Vehicle crossed during normal Tr");traffic.tick(2);need(traffic.entities().front().center.x>30,"Normal green did not release traffic after Tr");
}
void offsetsDoNotOverrideRotation(){
    auto s=scene();auto a=light(1,0),b=light(2,1),parallel=light(3,0);
    for(auto* l:{&a,&b,&parallel}){l->greenSeconds=10;l->yellowSeconds=2;l->trSeconds=3;}
    s.setTrafficLights({a,b,parallel});auto original=s.trafficLights();
    double guard=original[0].normalTr.guard;
    need(original[0].phase(guard+8)==LightPhase::Green && original[1].phase(guard+8)==LightPhase::Red,"Offset fixture did not start with group 1 green");
    s.tick(5);auto epoch=s.trafficLights()[0].normalTr.epoch;
    auto shifted=s.trafficLights();for(auto& l:shifted)l.offsetSeconds=15;shifted[2].offsetSeconds=4;s.setTrafficLights(shifted);shifted=s.trafficLights();
    need(shifted[2].offsetSeconds==15,"Loading mismatched member offsets did not synchronize the group");
    need(shifted[0].normalTr.epoch==epoch,"Editing only offsets restarted the common clock");
    need(shifted[0].phase(guard+8)==LightPhase::Green && shifted[1].phase(guard+8)==LightPhase::Red,"Independent offsets changed the shared group rotation");
    for(int step=0;step<1200;++step){double now=guard+step*.05;
        need(shifted[0].phase(now)==shifted[2].phase(now),"Lights in the same offset group lost synchronization");
        for(std::size_t i=0;i<shifted.size();++i){
            need(shifted[i].phase(now)==original[i].phase(now),"Stored offsets shifted a group out of its exclusive turn");
            need(shifted[i].trSeconds==3 && near(shifted[i].normalTr.cycle,original[i].normalTr.cycle),"Editing offsets changed Tr or cycle length");
            need(near(shifted[i].trRemaining(now),original[i].trRemaining(now)),"Editing offsets moved the shared Tr windows");
            if(shifted[i].trRemaining(now)>=0)need(shifted[i].phase(now)==LightPhase::Red,"Manual offset bypassed shared all-red Tr");
        }
    }
    auto file=std::filesystem::temp_directory_path()/("group-offsets-"+std::to_string(std::random_device{}())+".signals");
    s.saveTrafficLights(file.u8string());auto restored=scene();restored.loadTrafficLights(file.u8string());std::filesystem::remove(file);
    need(restored.trafficLights()[1].offsetSeconds==15 && restored.trafficLights()[1].trSeconds==3,"Group offsets or Tr did not persist");
}
#ifdef _WIN32
void sumoTest(){
    Map map(220,80,std::vector<Tile>(17600,Tile::Road));NodeGraph g;g.explicitDestinations=true;for(Vec2 p:std::vector<Vec2>{{10,40},{100,40},{210,40}})g.addNode(p);g.nodes[0].spawn=true;g.nodes[2].destination=true;g.connect(0,1,4,8);g.connect(1,2,4,8);for(auto& r:g.connections)r.roadType=1;
    Simulation s(map,42);s.setLanes(compileRoads(g).lanes);auto l=light(1,2);l.a={95,35};l.b={95,45};
    l.greenSeconds=.1;l.tgSeconds=8;
    auto first=light(2,0);first.a={50,60};first.b={50,70};first.greenSeconds=.1;first.yellowSeconds=0;first.trSeconds=1;
    s.setTrafficLights({first,l});SumoBackend backend(s,g,42);need(s.spawnOnLane(0,VehicleKind::Car),"SUMO Tr spawn failed");
    for(int i=0;i<225;++i){s.tick(.1);for(const auto& e:s.entities())need(e.center.x<100,"SUMO crossed before full normal Tr");}
    bool servedDuringTg=false;
    for(int i=0;i<400 && !s.completed();++i){s.tick(.1);for(const auto& e:s.entities())if(e.center.x>100 && s.trafficLights()[1].tgRemaining(s.seconds())>=0)servedDuringTg=true;}
    need(s.completed()==1 && servedDuringTg && !backend.collisions() && !backend.teleports(),"SUMO did not preserve green traffic service throughout Tg");
}
#endif
int main(int argc,char**){try{
#ifdef _WIN32
    if(argc>1){sumoTest();return 0;}
#endif
    fourGroupTgRotation();fourGroupRotation();offsetsDoNotOverrideRotation();manyGroups();nativeTests();std::cout<<"Normal shared Tg/Tr: full countdowns, exclusive groups, synchronization, persistence, traffic and RL handover passed\n";return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
