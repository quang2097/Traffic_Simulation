#include "traffic/NodeGraph.hpp"
#include "traffic/SumoBackend.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iostream>
#include <stdexcept>
using namespace traffic;
void need(bool ok,const char* why){if(!ok)throw std::runtime_error(why);}
NodeGraph scene(int count=7,bool reverse=false){
    NodeGraph g;g.explicitDestinations=true;
    for(Vec2 p:std::vector<Vec2>{{20,100},{140,100},{260,100}})g.addNode(p);
    g.nodes[1].roadStation=true;g.nodes[0].destination=g.nodes[2].destination=true;
    g.connect(0,1,4,8);g.connect(1,2,4,8);
    for(auto& road:g.connections){road.roadType=reverse?2:1;road.laneCount=count;road.reverseLaneCount=reverse?count:0;}
    return g;
}
int physical(const std::vector<DirectedLane>& lanes,int road,int direction,int index){
    for(std::size_t i=0;i<lanes.size();++i)if(lanes[i].roadGroup==road && lanes[i].travelDirection==direction && lanes[i].roadLane==index)return static_cast<int>(i);
    throw std::runtime_error("Missing lane");
}
void model(){
    for(bool reverse:{false,true}){
        auto g=scene(7,reverse);int road=reverse?1:0;
        auto lights=roadSignalTimers(g,{},road,1,{2,5,7});
        auto compiled=compileRoads(g).lanes;
        for(int lane=0;lane<7;++lane){
            const auto& path=compiled[physical(compiled,road,reverse?1:0,lane)];
            for(int i=0;i<3;++i){
                auto d=lights[i].b-lights[i].a,p=path.points.back()-lights[i].a;
                double t=(p.x*d.x+p.y*d.y)/(d.x*d.x+d.y*d.y);
                bool covers=t>0 && t<1;
                need(covers==(lane+1>=lights[i].firstLane && lane+1<=lights[i].lastLane),"Stop line covers the wrong lane");
            }
        }
        Simulation sim(Map(280,200,std::vector<Tile>(56000,Tile::Road)),42);sim.setTrafficLights(lights);lights=sim.trafficLights();
        lights[0].greenSeconds=7;lights[1].greenSeconds=13;lights[2].greenSeconds=19;
        lights[0].offsetSeconds=0;lights[1].offsetSeconds=15;lights[2].offsetSeconds=21;
        sim.setTrafficLights(lights);
        need(sim.trafficLights()[0].phase(0)==LightPhase::Green && sim.trafficLights()[1].phase(0)==LightPhase::Red,"Road timers do not run independently");
        auto file=std::filesystem::temp_directory_path()/("lane-timers-"+std::to_string(std::random_device{}())+".signals");
        sim.saveTrafficLights(file.u8string());sim.loadTrafficLights(file.u8string());std::filesystem::remove(file);
        lights=sim.trafficLights();need(lights[1].firstLane==3 && lights[1].lastLane==5 && lights[1].signalRoad==road && lights[1].greenSeconds==13,"Lane ranges or timings were not saved");
        auto two=roadSignalTimers(g,lights,road,1,{4,7});need(two.size()==2 && two[0].id==lights[0].id && two[1].greenSeconds==13,"Changing to two timers lost retained settings");
        auto one=roadSignalTimers(g,two,road,1,{7});need(one.size()==1 && one[0].firstLane==1 && one[0].lastLane==7,"Changing to one timer left extra stop lines");
        for(const auto& ends:std::vector<std::vector<int>>{{},{0,7},{2,2,7},{4,3,7},{2,8},{1,2,3,7},{6}}){
            bool rejected=false;try{roadSignalTimers(g,lights,road,1,ends);}catch(const std::invalid_argument&){rejected=true;}need(rejected,"Invalid lane partition accepted");
        }
        auto legacy=roadSignalAtNode(g,road,1);TrafficLight l;l.a=legacy.a;l.b=legacy.b;l.anchorNode=1;l.outDirection=legacy.outDirection;l.greenSeconds=17;
        auto upgraded=roadSignalTimers(g,{l},road,1,{3,7});need(upgraded.size()==2 && upgraded[0].greenSeconds==17 && upgraded[1].greenSeconds==17,"Legacy full-road light was not replaced");
        if(reverse){auto opposite=roadSignalTimers(g,lights,0,1,{7});need(opposite.size()==4,"Editing one approach removed opposite signals");}
    }
    auto g=scene(1);need(roadSignalTimers(g,{},0,1,{1}).size()==1,"Single-lane road cannot use a timer");
}
void incomingGeometry(){
    for(bool twoWay:{false,true})for(int rotation=0;rotation<4;++rotation){
        auto g=scene(5,twoWay);g.connections[0].reverseLaneCount=twoWay?2:0;
        g.connections[0].forwardWidths={3,4,3.5,5,4};g.connections[0].reverseWidths=twoWay?std::vector<double>{3,5}:std::vector<double>{};
        g.connections[0].endWidth=5;
        for(auto& node:g.nodes)for(int turn=0;turn<rotation;++turn){auto d=node.position-Vec2{140,100};node.position=Vec2{140,100}+Vec2{-d.y,d.x};}
        auto lanes=compileRoads(g).lanes;
        for(int direction=0;direction<(twoWay?2:1);++direction){
            int node=direction?0:1;auto line=roadSignalAtNode(g,0,node);auto side=line.b-line.a;double width=length(side);side=side*(1/width);
            double low=1e100,high=-1e100;
            for(const auto& lane:lanes)if(lane.roadGroup==0){
                bool incoming=lane.travelDirection==direction;auto endpoint=incoming?lane.points.back():lane.points.front();auto p=endpoint-line.a;
                double across=p.x*side.x+p.y*side.y;
                if(incoming){
                    auto travel=lane.points.back()-lane.points[lane.points.size()-2];
                    need(travel.x*line.outDirection.x+travel.y*line.outDirection.y>0,"Signal controls traffic leaving the node");
                    double laneWidth=lane.pointWidths.back();low=std::min(low,across-laneWidth*.5);high=std::max(high,across+laneWidth*.5);
                    need(across>0 && across<width,"Signal misses an incoming lane");
                }else need(across<0 || across>width,"Two-way signal covers an outgoing lane");
            }
            need(std::abs(low)<1e-7 && std::abs(high-width)<1e-7,"Stop-line span does not match incoming lane widths");
        }
    }
    auto g=scene(3,true);TrafficLight old;old.a={140,85};old.b={140,115};old.outDirection={1,0};old.anchorNode=1;old.id=42;old.greenSeconds=17;old.trGroup=5;old.trJunction=1;
    std::vector<TrafficLight> lights{old};need(fitRoadSignals(g,lights),"Legacy full-road light was not refitted");
    need(lights[0].signalRoad==0 && lights[0].firstLane==1 && lights[0].lastLane==3,"Legacy light lost its incoming approach");
    need(lights[0].id==42 && lights[0].greenSeconds==17 && lights[0].trGroup==5,"Refitting changed timing, identity or linked group");
    need(!fitRoadSignals(g,lights),"Refitting unchanged lights is not stable");
    lights[0].outDirection={-1,0};need(fitRoadSignals(g,lights) && lights[0].controlledDirection().x>.99,"Road-bound light did not recover its incoming direction");
    TrafficLight manual=old;manual.anchorNode=-1;lights={manual};need(!fitRoadSignals(g,lights),"Refitting changed a manually drawn light");
}
void trafficTest(bool sumo){
    auto g=scene(3);auto lanes=compileRoads(g).lanes;
    Simulation sim(Map(280,200,std::vector<Tile>(56000,Tile::Road)),42);sim.setLanes(lanes);sim.setCollisionWorkers(1);
    sim.setStuckVehicleSettings({false,30,false,60});sim.setTrafficRecoverySettings({false,1,25});
    auto routing=sim.routingSettings();routing.spreadAtSignals=false;sim.setRoutingSettings(routing);
    auto profile=defaultProfiles()[2];profile.length.stdDev=profile.width.stdDev=0;profile.motion.speedStdDev=profile.motion.accelerationStdDev=0;sim.setProfile(VehicleKind::Car,profile);
    auto lights=roadSignalTimers(g,{},0,1,{1,2,3});
    for(int i=0;i<3;++i){lights[i].greenSeconds=i==1?1000:1;lights[i].yellowSeconds=0;lights[i].redSeconds=1000;lights[i].offsetSeconds=i==1?0:1;}
    sim.setTrafficLights(lights);
#ifdef _WIN32
    std::unique_ptr<SumoBackend> backend;if(sumo)backend=std::make_unique<SumoBackend>(sim,g,42);
#endif
    for(int i=0;i<3;++i)need(sim.spawnOnLane(physical(lanes,0,0,i),VehicleKind::Car,physical(lanes,1,0,i)),"Cannot spawn lane test vehicle");
    for(int i=0;i<500;++i)sim.tick(.1);
    need(sim.completed()==1 && sim.entities().size()==2,"Green lane did not pass independently of its red neighbors");
    for(const auto& entity:sim.entities())need(entity.center.x<140,"A red lane crossed its stop line");
    lights=sim.trafficLights();for(auto& light:lights){light.greenSeconds=1000;light.offsetSeconds=0;}sim.setTrafficLights(lights);
    for(int i=0;i<500 && sim.completed()<3;++i)sim.tick(.1);
    need(sim.completed()==3,"Green did not release the remaining lane groups");
#ifdef _WIN32
    if(backend)need(!backend->collisions() && !backend->teleports(),"SUMO needed collision or teleport recovery");
#endif
}
int main(int argc,char**){try{incomingGeometry();model();trafficTest(argc>1);std::cout<<"Incoming signal geometry, refitting, lane groups, persistence and independent traffic passed\n";return 0;}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
