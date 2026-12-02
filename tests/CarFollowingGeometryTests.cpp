#include "traffic/Simulation.hpp"
#include <cmath>
#include <iostream>
#include <stdexcept>

using namespace traffic;
namespace traffic {
struct JunctionPriorityTestAccess {
    static double speed(Simulation& s,bool snapshot) {
        s.drivingSnapshot_.clear();
        if(snapshot)s.prepareDrivingSnapshot(.01);
        return s.carFollowingSpeed(s.entities_.front());
    }
};
}
namespace {
void need(bool ok,const char* message) { if(!ok)throw std::runtime_error(message); }
Entity actor(std::uint64_t id,Vec2 position,double length=4) {
    Entity e;e.id=id;e.center=position;e.length=length;e.width=1.8;
    e.speed=0;e.desiredSpeed=20;e.deceleration=4.5;e.tau=1;e.minGap=.7;
    e.path={position,{100,position.y}};e.pathHeadings={0,0};e.next=1;
    return e;
}
std::vector<Entity>& fleet(Simulation& s) { return const_cast<std::vector<Entity>&>(s.entities()); }
void horizons(bool sampled,bool snapshot,bool reverse) {
    Simulation s(Map(140,100,std::vector<Tile>(14000,Tile::Road)),42);
    auto follower=actor(1,{10,10});
    if(sampled) {
        follower.path={follower.center};follower.pathHeadings={0};
        for(int i=1;i<=1800;++i) {
            follower.path.push_back({10+i*.05,10});follower.pathHeadings.push_back(0);
            if(i%17==0) { follower.path.push_back(follower.path.back());follower.pathHeadings.push_back(0); }
        }
    }
    auto parallel=actor(2,{20,20});
    auto leader=actor(3,{40,10},30);leader.waitingForLight=true;
    auto distant=actor(4,{90,10});distant.waitingForManeuver=true;
    fleet(s)={follower};
    if(reverse)fleet(s).insert(fleet(s).end(),{distant,leader,parallel});
    else fleet(s).insert(fleet(s).end(),{parallel,leader,distant});
    const double expected=Simulation::safeFollowingSpeed(13-.7,0,4.5,4.5,1,.01);
    const double actual=JunctionPriorityTestAccess::speed(s,snapshot);
    need(std::abs(actual-expected)<1e-10,"A long leader beyond the short body's horizon was missed");
    need(s.entities()[0].following && s.entities()[0].signalQueue && !s.entities()[0].maneuverQueue,"Leader queue flags changed");
}
void corner(bool snapshot) {
    Simulation s(Map(140,100,std::vector<Tile>(14000,Tile::Road)),42);
    auto follower=actor(1,{10,10});follower.speed=10;
    follower.path={{10,10},{50,10},{50,80}};
    follower.pathHeadings={0,0,std::acos(-1.)*.5};
    auto parallel=actor(2,{20,20});
    auto leader=actor(3,{50,30},30);leader.heading=std::acos(-1.)*.5;
    fleet(s)={follower,parallel,leader};
    const double expected=Simulation::safeFollowingSpeed(43-.7,0,4.5,4.5,1,.01);
    need(std::abs(JunctionPriorityTestAccess::speed(s,snapshot)-expected)<1e-10,"Leader after a path corner was missed");
}
void ties(bool snapshot,bool reverse) {
    Simulation s(Map(140,100,std::vector<Tile>(14000,Tile::Road)),42);
    auto a=actor(2,{20,10}),b=actor(3,{20,10});
    a.waitingForLight=true;b.waitingForManeuver=true;
    fleet(s)={actor(1,{10,10}),reverse?b:a,reverse?a:b};
    JunctionPriorityTestAccess::speed(s,snapshot);
    need(s.entities()[0].signalQueue==!reverse && s.entities()[0].maneuverQueue==reverse,"Equal-speed leaders lost their original queue order");
}
}
int main() {
    try {
        for(bool snapshot:{false,true}) {
            for(bool sampled:{false,true})for(bool reverse:{false,true})horizons(sampled,snapshot,reverse);
            corner(snapshot);for(bool reverse:{false,true})ties(snapshot,reverse);
        }
        std::cout<<"Sampled paths, duplicate points, variable horizons, corners, queue ties and snapshot fallback passed\n";
    } catch(const std::exception& error) { std::cerr<<error.what()<<'\n';return 1; }
}
