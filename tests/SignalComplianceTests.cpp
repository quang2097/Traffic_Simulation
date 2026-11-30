#include "traffic/Simulation.hpp"
#include "traffic/Demo.hpp"
#include "traffic/Geometry.hpp"
#include "traffic/NodeGraph.hpp"
#include <cmath>
#include <iostream>
#include <map>
#include <stdexcept>
using namespace traffic;
bool crossed(const Entity& from,const Entity& to,const TrafficLight& light){
    if(!light.controlsMovement(from.center,to.center))return false;
    auto d=light.controlledDirection(),mid=(light.a+light.b)*.5;
    auto front=[&](const Entity& e){double result=-1e100;for(auto p:corners(e.footprint())){auto v=p-mid;result=std::max(result,v.x*d.x+v.y*d.y);}return result;};
    if(front(from)>=1e-6 || front(to)<1e-6)return false;
    double padding;auto sweep=geometry::swept(from.footprint(),to.footprint(),padding);
    return geometry::distance(sweep,{light.a,light.b})<=padding+1e-6;
}
void contactTests(){
    TrafficLight light;light.a={30,5};light.b={30,25};light.outDirection={1,0};light.greenSeconds=1;light.yellowSeconds=1;light.redSeconds=1000;light.offsetSeconds=2;
    if(!light.controlsDirection({1e-12,0}) || light.controlsDirection({0,1e-12}) || light.controlsDirection({-1e-12,0}))throw std::runtime_error("Signal direction depends on movement-step size");
    for(int rotation=0;rotation<4;++rotation){
        auto rotate=[&](Vec2 p){p=p-Vec2{30,15};for(int i=0;i<rotation;++i)p={-p.y,p.x};return p+Vec2{50,50};};
        auto gate=light;gate.a=rotate(light.a);gate.b=rotate(light.b);auto d=gate.b-gate.a;gate.outDirection={d.y,-d.x};
        Footprint touching{rotate({28,15}),rotation*std::acos(-1.)*.5,4,2};
        if(gate.isClearingStopLine(touching))throw std::runtime_error("Touching a stop line was treated as committed entry");
        auto contact=touching;contact.center=contact.center+gate.controlledDirection()*5e-9;
        if(gate.isClearingStopLine(contact))throw std::runtime_error("Numerical contact was treated as committed entry");
        auto entered=touching;entered.center=entered.center+gate.controlledDirection()*.1;
        if(!gate.isClearingStopLine(entered))throw std::runtime_error("Genuine prior entry lost its clearance on red");
    }
    for(bool committed:{false,true}){
        Simulation sim(Map(80,30,std::vector<Tile>(2400,Tile::Road)),42);sim.setCollisionWorkers(1);sim.setStuckVehicleSettings({false,30,false,60});sim.setTrafficRecoverySettings({false,1,25});
        auto settings=sim.routingSettings();settings.rtsStyle=settings.spreadAtSignals=settings.refreshMovingRoutes=false;sim.setRoutingSettings(settings);
        sim.setProfile(VehicleKind::Car,{{4,0},{2,0},{.5,0},{3,0,3,0},1});sim.setTrafficLights({light});
        if(!sim.spawnAt({20,15},{70,15},VehicleKind::Car,0))throw std::runtime_error("Contact fixture spawn failed");
        auto& e=const_cast<std::vector<Entity>&>(sim.entities()).front();e.center={committed?28.1:28.,15};e.path={e.center,{70,15}};e.pathHeadings={0,0};e.next=1;e.segmentProgress=0;
        if(!committed)e.acceleration=.5;
        sim.tick(2);
        if(!committed && sim.entities().front().center.x>28+1e-7)throw std::runtime_error("A touching vehicle crossed red");
        if(committed && sim.entities().front().center.x<=30)throw std::runtime_error("A previously entered vehicle could not clear red");
    }
}
int main(int argc,char** argv){try{
    contactTests();
    bool mixed=argc>1;unsigned seed=argc>2?static_cast<unsigned>(std::stoul(argv[2])):42;
    const std::string root=std::string(TRAFFIC_TEST_ROOT)+"/tests/fixtures/signal-compliance/";
    auto graph=NodeGraph::load(root+"seven-lane-routing4.nodes");auto network=compileRoads(graph);
    auto map=Map::fromPng(root+"custom-map3.png",1);validateRoadMask(network.lanes,map);
    if(argc>1 && std::string(argv[1]).find("routes")==0){
        bool heavy=std::string(argv[1])!="routes";
        auto kind=std::string(argv[1])=="routes-bus"?VehicleKind::Bus:heavy?VehicleKind::Truck:VehicleKind::Car;
        int checked=0;
        for(std::size_t i=0;i<network.lanes.size();++i){const auto& lane=network.lanes[i];if(!lane.entry || lane.sourceNode<0 || !graph.nodes[lane.sourceNode].spawn)continue;
            // These approaches admit the fixed heavy profiles on this compact
            // fixture. Cover every allowed exit on them, including the merges
            // that stalled with the rear still inside the junction.
            if(heavy && lane.sourceNode!=1 && !(kind==VehicleKind::Truck && lane.sourceNode==3))continue;
            std::vector<bool> reachable(network.lanes.size());std::vector<int> pending{static_cast<int>(i)};reachable[i]=true;
            for(std::size_t j=0;j<pending.size();++j)for(int next:network.lanes[pending[j]].successors)if(!reachable[next]){reachable[next]=true;pending.push_back(next);}
            for(std::size_t dest=0;dest<network.lanes.size();++dest){if(!reachable[dest] || !network.lanes[dest].destination || network.lanes[dest].destinationNode==lane.sourceNode)continue;
                Simulation single(map,42);single.setCollisionWorkers(1);single.setLanes(network.lanes);single.loadTrafficLights(root+"seven-lane-routing4.nodes.signals");
                single.setTrafficFlowSettings({true,false,.4,.15});single.setStuckVehicleSettings({false,30,false,60});single.setTrafficRecoverySettings({false,1,25});
                auto r=single.routingSettings();r.rtsStyle=r.spreadAtSignals=r.refreshMovingRoutes=false;single.setRoutingSettings(r);
                single.setProfile(kind,{{heavy?(kind==VehicleKind::Bus?10.:8.):4.,0},{heavy?2.4:1.8,0},{.5,0},{8,0,3,0},1});
                if(!single.spawnOnLane(static_cast<int>(i),kind,static_cast<int>(dest)))throw std::runtime_error("Allowed route could not spawn: "+std::to_string(i)+" -> "+std::to_string(dest));
                for(int step=0;step<9000 && !single.entities().empty();++step){
                    auto before=single.entities().front();auto lights=single.trafficLights();double now=single.seconds();
                    std::vector<bool> permission;for(const auto& light:lights)permission.push_back(single.routePermitsRed(before,light));
                    single.tick(.01);
                    if(single.entities().empty())break;
                    const auto& after=single.entities().front();
                    if(!map.fits(after.footprint()))throw std::runtime_error("Turn left the road mask");
                    for(std::size_t k=0;k<lights.size();++k)if(crossed(before,after,lights[k]) && lights[k].phase(now)!=LightPhase::Green && (!permission[k] || lights[k].trRemaining(now)>=0)){
                        std::cerr<<"route "<<i<<" -> "<<dest<<" t="<<now<<" light="<<lights[k].id<<" from="<<before.center.x<<','<<before.center.y<<" to="<<after.center.x<<','<<after.center.y<<" phase="<<static_cast<int>(lights[k].phase(now))<<" Tr="<<lights[k].trRemaining(now)<<" permission="<<permission[k]<<'\n';
                        throw std::runtime_error("Allowed route crossed a red/Tr signal");
                    }
                }
                std::cout<<std::unitbuf<<"route "<<i<<" -> "<<dest<<" completed="<<single.completed()<<'\n';
                if(single.completed()!=1 || !single.entities().empty()){
                    for(const auto& e:single.entities())std::cout<<"stop="<<stopReasonName(single.stopReason(e))<<" at="<<e.center.x<<','<<e.center.y<<" stage="<<e.networkStage<<" heading="<<e.heading<<" next="<<e.next<<" size="<<e.path.size()<<" status="<<e.junctionStatus<<'\n';
                    throw std::runtime_error("Allowed route stalled: "+std::to_string(i)+" -> "+std::to_string(dest));
                }
                ++checked;
            }
        }
        int expected=heavy?(kind==VehicleKind::Bus?3:6):12;
        if(checked!=expected)throw std::runtime_error("Expected every selected route to complete");
        return 0;
    }
    Simulation s(map,seed);s.setCollisionWorkers(1);s.setLanes(network.lanes);s.loadTrafficLights(root+"seven-lane-routing4.nodes.signals");
    s.setTrafficFlowSettings({true,false,.4,.15});s.setStuckVehicleSettings({false,30,false,60});s.setTrafficRecoverySettings({false,1,25});
    auto routing=s.routingSettings();routing.rtsStyle=routing.spreadAtSignals=routing.refreshMovingRoutes=false;s.setRoutingSettings(routing);
    s.setProfile(VehicleKind::Car,{{2,0},{1,0},{.5,0},{8,0,3,0},1});
    if(mixed){auto profiles=vietnameseCityProfiles();for(int k=0;k<vehicleKindCount;++k)s.setProfile(static_cast<VehicleKind>(k),profiles[k]);}
    int offered=0;
    for(std::size_t i=0;i<network.lanes.size();++i){const auto& lane=network.lanes[i];if(lane.entry && lane.sourceNode>=0 && graph.nodes[lane.sourceNode].spawn){if(mixed?s.spawnRandomOnLane(static_cast<int>(i)):s.spawnOnLane(static_cast<int>(i),VehicleKind::Car))++offered;}}
    std::cout<<std::unitbuf<<"engine=Native mixed="<<mixed<<" seed="<<seed<<" lanes="<<network.lanes.size()<<" spawned="<<offered<<"\n";
    int violations=0,permitted=0,green=0;
    for(int step=0;step<9000;++step){
        std::map<std::uint64_t,Entity> before;for(const auto& e:s.entities())before.emplace(e.id,e);
        std::map<std::pair<std::uint64_t,std::uint64_t>,bool> permission;for(const auto& e:s.entities())for(const auto& l:s.trafficLights())permission[{e.id,l.id}]=s.routePermitsRed(e,l);
        auto lights=s.trafficLights();double now=s.seconds();s.tick(.01);
        for(const auto& e:s.entities()){auto old=before.find(e.id);if(old==before.end())continue;
            for(const auto& light:lights)if(crossed(old->second,e,light)){
                auto phase=light.phase(now);bool allow=permission[{e.id,light.id}];bool tr=light.trRemaining(now)>=0;
                if(phase==LightPhase::Green)++green;else if(allow && !tr)++permitted;else{++violations;std::cout<<"VIOLATION t="<<now<<" vehicle="<<e.id<<" light="<<light.id<<" Tr="<<tr<<" permission="<<allow<<" from="<<old->second.center.x<<','<<old->second.center.y<<" to="<<e.center.x<<','<<e.center.y<<" stage="<<e.networkStage<<" open="<<e.inOpenJunction<<"\n";}
            }
        }
    }
    std::cout<<"completed="<<s.completed()<<" green_crossings="<<green<<" permitted_red="<<permitted<<" illegal="<<violations<<"\n";
    if(!offered)throw std::runtime_error("No supplied-map vehicles spawned");
    if(violations)throw std::runtime_error("Vehicles crossed saved red/Tr signals");
    if(!green || !s.completed())throw std::runtime_error("Signal compliance stopped all traffic instead of admitting legal trips");
    return 0;
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
