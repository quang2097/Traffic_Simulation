#include "traffic/NodeGraph.hpp"
#include <chrono>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <stdexcept>

using namespace traffic;
namespace {
// Hash explicit fields, never struct padding. Include every step so a run that
// happens to drain to the same empty fleet cannot hide trajectory differences.
struct Digest {
    std::uint64_t value=14695981039346656037ull;
    void add(std::uint64_t word) { value^=word;value*=1099511628211ull; }
    void real(double number) { std::uint64_t bits;std::memcpy(&bits,&number,sizeof(bits));add(bits); }
    void observe(const Simulation& s) {
        real(s.seconds());add(s.completed());add(s.entities().size());
        add(s.physicalCollisionEvents());add(s.compressedGapEvents());
        add(s.emergencyBrakeEvents());add(s.contactLimitEvents());
        add(s.removedStuckVehicles());add(s.junctionAdmissions());
        for(const auto& e:s.entities()) {
            add(e.id);real(e.center.x);real(e.center.y);real(e.heading);real(e.speed);
            real(e.stoppedSeconds);real(e.currentStopSeconds);real(e.longestStopSeconds);
            add(e.next);add(e.networkStage);add(e.routeRevision);
            add(e.following);add(e.signalQueue);add(e.maneuverQueue);
            add(e.waitingForLight);add(e.waitingForManeuver);add(e.waitingForJunction);
        }
        const auto stops=s.stopStatistics();real(stops.totalSeconds);real(stops.maxSeconds);
    }
};
void configure(Simulation& s) {
    s.setCollisionWorkers(1);
    auto r=s.routingSettings();r.rtsStyle=r.spreadAtSignals=r.refreshMovingRoutes=false;
    s.setRoutingSettings(r);s.setTrafficRecoverySettings({false,1,25});
    s.setStuckVehicleSettings({false,30,false,60});
}
void run(const std::string& mode,unsigned seed,int steps) {
    const bool network=mode=="junction";
    Simulation s(Map(420,140,std::vector<Tile>(420*140,Tile::Road)),seed);
    configure(s);
    std::vector<int> entries;
    if(network) {
        const std::string root=std::string(TRAFFIC_TEST_ROOT)+"/tests/fixtures/signal-compliance/";
        auto graph=NodeGraph::load(root+"seven-lane-routing4.nodes");
        auto roads=compileRoads(graph);
        s=Simulation(Map::fromPng(root+"custom-map3.png",1),seed);configure(s);
        s.setLanes(roads.lanes);s.loadTrafficLights(root+"seven-lane-routing4.nodes.signals");
        s.setTrafficFlowSettings({true,false,.4,.15});
        const auto profiles=vietnameseCityProfiles();
        for(int i=0;i<vehicleKindCount;++i)s.setProfile(static_cast<VehicleKind>(i),profiles[i]);
        for(std::size_t i=0;i<roads.lanes.size();++i) {
            const auto& lane=roads.lanes[i];
            if(lane.entry && lane.sourceNode>=0 && graph.nodes[lane.sourceNode].spawn)entries.push_back(static_cast<int>(i));
        }
    } else {
        auto& fleet=const_cast<std::vector<Entity>&>(s.entities());
        for(int row=0;row<8;++row)for(int col=0;col<12;++col) {
            Entity e;e.id=fleet.size()+1;e.center={20.+col*12,10.+row*15};
            e.length=4;e.width=1.8;e.minGap=.7;e.tau=1;e.acceleration=2;
            e.speed=col==11?0:3;e.desiredSpeed=col==11?0:6;e.next=1;
            e.path={e.center};e.pathHeadings={0};e.goal={400,e.center.y};
            if(mode=="sampled")for(double x=e.center.x+.05;x<200;x+=.05) {
                e.path.push_back({x,e.center.y});e.pathHeadings.push_back(0);
            }
            e.path.push_back(e.goal);e.pathHeadings.push_back(0);fleet.push_back(std::move(e));
        }
    }
    Digest digest;
    const auto start=std::chrono::steady_clock::now();
    for(int step=0;step<steps;++step) {
        if(network && step%100==0)for(int entry:entries)s.spawnRandomOnLane(entry);
        s.tick(.01);digest.observe(s);
    }
    const double wall=std::chrono::duration<double>(std::chrono::steady_clock::now()-start).count();
    for(const auto& e:s.entities())if(!s.map().fits(e.footprint()))throw std::runtime_error("Vehicle left map");
    if(s.physicalCollisionEvents())throw std::runtime_error("Physical collision in benchmark");
    std::cout<<mode<<','<<seed<<','<<steps<<','<<s.entities().size()<<','<<s.completed()<<','
             <<std::hex<<digest.value<<std::dec<<','<<std::setprecision(9)<<wall<<'\n';
}
}
int main(int argc,char** argv) {
    try {
        const std::string mode=argc>1?argv[1]:"all";
        const unsigned seed=argc>2?static_cast<unsigned>(std::stoul(argv[2])):42;
        const int steps=argc>3?std::stoi(argv[3]):500;
        if(steps<=0)throw std::invalid_argument("Steps must be positive");
        std::cout<<"scenario,seed,steps,active,completed,state_digest,wall_seconds\n";
        if(mode=="all")for(const char* scenario:{"straight","sampled","junction"})run(scenario,seed,steps);
        else if(mode=="straight" || mode=="sampled" || mode=="junction")run(mode,seed,steps);
        else throw std::invalid_argument("Use all, straight, sampled or junction");
    } catch(const std::exception& error) { std::cerr<<error.what()<<'\n';return 1; }
}
