#include "traffic/TrainingEpisodes.hpp"
#include <iostream>
#include <limits>
#include <set>
#include <stdexcept>
using namespace traffic;
void need(bool value,const char* reason){if(!value)throw std::runtime_error(reason);}
int main(){try{
    TrainingEpisodeSettings settings;TrainingEpisodeSequence a,b;
    bool rejected=false;try{a.next();}catch(const std::logic_error&){rejected=true;}need(rejected,"Uninitialized episode sampling was allowed");
    a.begin(settings,42,77);for(int i=1;i<=5;++i){auto value=a.next();need(value.index==static_cast<unsigned>(i) && value.seed==42 && value.maximumVehicles==77,"Disabled randomization changed an episode");}
    settings.randomizeVehicleLimit=true;settings.randomizeSeed=true;settings.minimumVehicles=3;settings.maximumVehicles=7;
    a.begin(settings,321,77);b.begin(settings,321,77);std::set<int> limits;std::set<std::uint32_t> seeds{321};
    for(int i=1;i<=100;++i){auto x=a.next(),y=b.next();need(x.maximumVehicles>=3 && x.maximumVehicles<=7,"Random vehicle limit is outside the inclusive range");need(x.seed<=static_cast<std::uint32_t>(std::numeric_limits<int>::max()) && seeds.insert(x.seed).second,"Randomized seeds repeated or escaped the supported UI range");need(x.index==static_cast<unsigned>(i) && x.seed==y.seed && x.maximumVehicles==y.maximumVehicles,"Starting seed did not reproduce the sequence");limits.insert(x.maximumVehicles);}
    need(limits.size()>1,"Vehicle limits did not vary");
    settings.randomizeSeed=false;a.begin(settings,99,77);for(int i=0;i<10;++i)need(a.next().seed==99,"Fixed seed changed during randomized vehicle-limit resets");
    settings.minimumVehicles=settings.maximumVehicles=5;settings.randomizeSeed=true;a.begin(settings,99,77);for(int i=0;i<10;++i)need(a.next().maximumVehicles==5,"Single-value limit range failed");
    settings.minimumVehicles=6;rejected=false;try{a.begin(settings,1,50);}catch(const std::invalid_argument&){rejected=true;}need(rejected,"Inverted vehicle range was allowed");
    settings.minimumVehicles=1;settings.duration=std::numeric_limits<double>::quiet_NaN();rejected=false;try{a.begin(settings,1,50);}catch(const std::invalid_argument&){rejected=true;}need(rejected,"Invalid episode duration was allowed");
    std::cout<<"Deterministic episode sequences, bounded vehicle limits, optional unique seeds, fixed modes and validation passed\n";
}catch(const std::exception& e){std::cerr<<e.what()<<'\n';return 1;}}
