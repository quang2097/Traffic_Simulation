#include "traffic/TrainingData.hpp"
#include "traffic/NodeGraph.hpp"
#ifdef _WIN32
#include "traffic/SumoBackend.hpp"
#endif
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <stdexcept>
using namespace traffic;
void need(bool value,const char* why){if(!value)throw std::runtime_error(why);}
bool near(double a,double b){return std::abs(a-b)<1e-6;}
void queues(){
    TrafficLight a;a.id=1;a.a={100,0};a.b={100,20};a.outDirection={1,0};a.externallyControlled=true;a.externalPhase=LightPhase::Red;
    auto b=a;b.id=2;b.a={200,40};b.b={200,60};std::vector<TrafficLight> lights{a,b};auto regions=defaultSignalRegions(lights);
    SignalWaitTracker tracker;QueueConfig config{10,30,50,.05,false};
    tracker.update(lights,{},regions,0,config);need(tracker.takeQueueChanges().empty(),"Initial observation invented a class change");
    Entity car;car.id=1;car.center={95,10};car.length=4;car.width=2;car.speed=0;
    tracker.update(lights,{car},regions,2,config);need(tracker.snapshot().lights.at(1).queueAge==0,"None-to-short did not reset camera age");
    tracker.update(lights,{car},regions,5,config);auto state=tracker.snapshot();need(state.lights.at(1).queueAge==3 && state.lights.at(1).queueChanged==2,"Stable camera class did not age independently");
    auto tail=car;tail.id=2;tail.center.x=80;tracker.update(lights,{car,tail},regions,6,config);need(tracker.snapshot().lights.at(1).category==2 && tracker.snapshot().lights.at(1).queueAge==0,"Short-to-moderate did not reset age");
    tracker.update(lights,{car},regions,7,config);need(tracker.snapshot().lights.at(1).category==1,"Moderate-to-short was missed");
    car.center.x=99;car.speed=3;tracker.update(lights,{car},regions,8,config);
    auto final=tracker.snapshot();need(final.lights.at(1).category==0 && final.lights.at(1).wait.count==0,"Wait persisted until the rear cleared the stop line");
    need(final.totalWait>=state.totalWait,"Crossing erased accumulated reward delay");
    auto waits=tracker.takeCompleted();need(waits.back().outcome=="crossed" && waits.back().end==8,"Crossing did not immediately close the wait episode");
    auto events=tracker.takeQueueChanges();need(events.size()==4,"Camera changes were lost or duplicated");
    const int previous[]{0,1,2,1},current[]{1,2,1,0};const double times[]{2,6,7,8},durations[]{2,4,1,1};
    for(int i=0;i<4;++i)need(events[i].previous==previous[i] && events[i].current==current[i] && events[i].time==times[i] && events[i].previousDuration==durations[i],"Incorrect queue-change time or previous duration");
    need(final.lights.at(2).queueAge==8,"One camera reset another camera's age");
    auto timed=cameraClassificationFeatures(state,regions,true);need(timed.size()==12 && timed[2]==3 && timed[3]==5,"Timed camera feature layout is incorrect");
    auto folder=std::filesystem::temp_directory_path()/("camera-timing-"+std::to_string(std::random_device{}()));
    TrainingOptions options;options.practical=true;options.cameras=regions;options.cameraTiming=true;
    TrainingRecorder recorder;recorder.open(folder.u8string(),42,config,{},60,8,3,0,2,options);
    state.actionMask=final.actionMask={0,0,1};recorder.transition(state,-1,final,true,false);recorder.queueChanges(events);recorder.sample(final);recorder.close();
    auto read=[](auto p){std::ifstream in(p);return std::string(std::istreambuf_iterator<char>(in),{});};
    need(read(folder/"transitions.jsonl").find("\"schema\":7")!=std::string::npos && read(folder/"transitions.jsonl").find("\"camera_queue_age_s\":[3,5]")!=std::string::npos,"New camera timing fields were not recorded");
    need(read(folder/"camera_queue_changes.csv").find("6,1,0,1,2,4")!=std::string::npos,"A change inside a macro-step was not exported");
    std::filesystem::remove_all(folder);tracker.reset();tracker.update(lights,{},regions,0,config);need(tracker.snapshot().lights.at(1).queueAge==0 && tracker.takeQueueChanges().empty(),"New episode inherited camera history");
}
void stopTimers(bool sumo){
    Map map(300,100,std::vector<Tile>(30000,Tile::Road));NodeGraph graph;graph.explicitDestinations=true;
    for(Vec2 p:std::vector<Vec2>{{10,50},{100,50},{180,50},{290,50}})graph.addNode(p);
    graph.nodes[0].spawn=true;graph.nodes[3].destination=true;graph.connect(0,1,4,8);graph.connect(1,2,4,8);graph.connect(2,3,4,8);for(auto& road:graph.connections)road.roadType=1;
    Simulation simulation(map,42);simulation.setLanes(compileRoads(graph).lanes);simulation.setCollisionWorkers(1);
    TrafficLight a;a.id=1;a.a={100,40};a.b={100,60};a.outDirection={1,0};a.externallyControlled=true;a.externalPhase=LightPhase::Red;
    auto b=a;b.id=2;b.a.x=b.b.x=180;simulation.setTrafficLights({a,b});
#ifdef _WIN32
    std::unique_ptr<SumoBackend> backend;if(sumo)backend=std::make_unique<SumoBackend>(simulation,graph,42);
#endif
    need(simulation.spawnOnLane(0,VehicleKind::Car),"Stop timer fixture could not spawn");
    for(int i=0;i<600 && (simulation.entities().empty() || simulation.entities().front().signalStopSeconds<2);++i)simulation.tick(.1);
    need(simulation.entities().size()==1 && simulation.entities()[0].signalStopSeconds>=2,"Red-light wait did not accumulate");
    const double total=simulation.entities()[0].stoppedSeconds;a.externalPhase=LightPhase::Green;simulation.setTrafficLights({a,b});
    bool crossed=false;for(int i=0;i<600 && !crossed;++i){simulation.tick(.01);need(!simulation.entities().empty(),"Vehicle vanished at the first light");const auto& e=simulation.entities()[0];if(e.center.x+std::cos(e.heading)*e.length*.5>100){if(e.signalStopSeconds!=0)std::cerr<<"Crossing x="<<e.center.x<<" y="<<e.center.y<<" heading="<<e.heading<<" stop="<<e.signalStopSeconds<<" total="<<e.stoppedSeconds<<" time="<<simulation.seconds()<<'\n';need(e.signalStopSeconds==0,"Stop timer did not reset on the first forward crossing");need(e.stoppedSeconds>=total,"Crossing erased trip-wide stop statistics");crossed=true;}}
    need(crossed,"Vehicle did not cross the green light");
    for(int i=0;i<600 && (simulation.entities().empty() || simulation.entities().front().signalStopSeconds<2);++i)simulation.tick(.1);
    need(!simulation.entities().empty() && simulation.entities()[0].signalStopSeconds>=2,"Stop timer did not restart at the second red light");
    b.externalPhase=LightPhase::Green;simulation.setTrafficLights({a,b});crossed=false;
    for(int i=0;i<600 && !crossed;++i){simulation.tick(.01);need(!simulation.entities().empty(),"Vehicle vanished at the second light");const auto& e=simulation.entities()[0];if(e.center.x+std::cos(e.heading)*e.length*.5>180){need(e.signalStopSeconds==0 && e.stoppedSeconds+1e-6>=total+2,"Second crossing did not reset only the signal timer");crossed=true;}}
    need(crossed,"Vehicle did not cross the second green light");
}
int main(int argc,char**){try{if(argc==1)queues();stopTimers(argc>1);std::cout<<"Camera change clocks/events and immediate per-light stop reset passed\n";}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
