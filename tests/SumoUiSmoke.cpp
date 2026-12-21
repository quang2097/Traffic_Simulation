#include "traffic/SimulationView.hpp"
#include "traffic/ConfigurationBundle.hpp"
#include "imgui.h"
#include "imgui_internal.h"
#include <iostream>
#include <stdexcept>
#include <string>
#include <chrono>
#include <thread>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <iomanip>
#include <limits>
#include <cmath>

namespace {
void require(bool condition,const char* message){if(!condition)throw std::runtime_error(message);}
void render(traffic::SimulationView& view,double seconds=0){
    ImGui::NewFrame();view.frame(seconds);ImGui::Render();
    require(ImGui::GetDrawData() && ImGui::GetDrawData()->TotalVtxCount>0,"UI generated no map or controls");
}
}
namespace traffic {
struct SimulationViewTestAccess {
    static void auditSavedPolicy(SimulationView& view,const char* configuration,const char* python,const char* weights,const char* folder,double duration,bool fixed,int seed,int maximumVehicles){
        require(std::isfinite(duration) && duration>0 && maximumVehicles>0,"Audit requires a positive duration and vehicle cap");
        view.loadConfiguration(configuration);view.stopPolicy();view.policyRuntime_.shutdown();
        view.configurationPolicyPending_=false;view.configurationEnablePolicy_=false;view.seed_=seed;view.maximumVehicles_=maximumVehicles;
        view.reset();require(view.engineReady_,view.status_.c_str());view.workspace_=6;
        if(!fixed){
            view.policyRuntime_.load(python,std::string(TRAFFIC_PROJECT_ROOT)+"/scripts/rl_policy_worker.py",weights,"Auto");
            const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(40);
            while(!view.policyRuntime_.loaded() || view.policyRuntime_.busy()){
                view.pollPolicy(false);if(std::chrono::steady_clock::now()>until)throw std::runtime_error("Audit policy did not load");
                std::this_thread::sleep_for(std::chrono::milliseconds(1));
            }
            view.enableLoadedPolicy();
        }
        const auto output=std::filesystem::u8path(folder);std::filesystem::create_directories(output);
        std::ofstream states(output/"states.jsonl");states<<std::setprecision(17);
        std::uint64_t previous=0;std::vector<std::uint64_t> counts(5);double nextSample=0;int samples=0;
        const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(240);
        while(view.simulation_.seconds()+1e-9<duration){
            view.pollPolicy();advancePolicy(view,.1);
            const auto replies=view.policyRuntime_.completedInferences();if(replies>previous){counts.at(view.trainingAction_<0?4:view.trainingAction_)+=replies-previous;previous=replies;}
            if(view.simulation_.seconds()+1e-9>=nextSample){
                auto state=view.trainingSnapshot();const auto& contract=view.policyRuntime_.contract();
                auto values=!fixed?cameraClassificationFeatures(state,contract.cameras,contract.cameraTiming,contract.greenHistory):cameraClassificationFeatures(state,view.policyRegions_,true,true);
                states<<"{\"time\":"<<state.time<<",\"observation\":[";for(std::size_t i=0;i<values.size();++i){if(i)states<<',';states<<values[i];}
                states<<"],\"mask\":[";for(std::size_t i=0;i<state.actionMask.size();++i){if(i)states<<',';states<<state.actionMask[i];}
                states<<"],\"last_action\":"<<(view.trainingAction_<0?4:view.trainingAction_)<<",\"max_stop\":"<<state.currentMaxStop<<",\"mean_stop\":"<<state.currentMeanStop<<"}\n";
                nextSample+=1;++samples;
            }
            if(std::chrono::steady_clock::now()>until)throw std::runtime_error("Saved-config policy audit exceeded its time budget");
        }
        auto stats=view.simulation_.stopStatistics();auto state=view.trainingSnapshot();std::ofstream report(output/"summary.json");report<<std::setprecision(17);
        report<<"{\"seed\":"<<seed<<",\"vehicle_cap\":"<<maximumVehicles<<",\"seconds\":"<<view.simulation_.seconds()<<",\"completed\":"<<view.simulation_.completed()<<",\"active\":"<<view.simulation_.entities().size()
              <<",\"mean_stop\":"<<stats.meanSeconds<<",\"max_stop\":"<<stats.maxSeconds<<",\"removed\":"<<view.simulation_.removedJunctionVehicles()
              <<",\"camera_stopped_vehicle_seconds\":"<<state.observedDelay<<",\"current_max_stop_s\":"<<state.currentMaxStop
              <<",\"engine\":\""<<(view.engine_==SimulationEngine::Native?"Native":"SUMO")<<"\",\"action_counts\":[";
        for(std::size_t i=0;i<counts.size();++i){if(i)report<<',';report<<counts[i];}report<<"],\"samples\":"<<samples<<"}\n";
        view.stopPolicy();view.policyRuntime_.shutdown();
    }
    static void advancePolicy(SimulationView& view,double seconds){
        const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(30);
        while(!view.advanceTick(seconds)){
            require(view.engineReady_,view.status_.c_str());
            if(std::chrono::steady_clock::now()>until)throw std::runtime_error("Policy tick did not resume after inference");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
    }
    static void policyLatency(SimulationView& view,const char* python,const char* script,const char* weights,const char* report){
        const auto root=std::filesystem::path(TRAFFIC_PROJECT_ROOT)/"Map";
        view.source_=Map::fromPng((root/"hallo.png").u8string(),1);view.graph_=NodeGraph::load((root/"hallo.nodes").u8string());
        view.lights_.clear();view.running_=false;view.seed_=900;view.reset();
        view.simulation_.loadTrafficLights((root/"hallo.nodes.signals").u8string());view.lights_=view.simulation_.trafficLights();
        view.policyRegions_=defaultSignalRegions(view.lights_);view.automatic_=true;view.maximumVehicles_=30;view.workspace_=6;
        for(auto& node:view.graph_.nodes)if(node.spawn)node.rate=.5;
        view.policyRuntime_.load(python,script,weights,"Auto");
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(90);
        while(!view.policyRuntime_.loaded() || view.policyRuntime_.busy()){
            view.pollPolicy(false);if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Delayed worker did not load");
            std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        view.enableLoadedPolicy();const auto workerId=view.policyRuntime_.workerProcessId();require(workerId!=0,"Loaded Python worker has no process identity");
        double pendingAdvance=0;std::ostringstream phases;phases<<std::setprecision(17);
        while(view.simulation_.seconds()+1e-9<30){
            view.pollPolicy();const bool pending=view.policyRuntime_.busy();const auto replies=view.policyRuntime_.completedInferences();const double before=view.simulation_.seconds();
            view.advanceTick(.1);const double after=view.simulation_.seconds();if(pending && replies==view.policyRuntime_.completedInferences())pendingAdvance+=after-before;
            require(view.policyRuntime_.workerProcessId()==workerId,"Python was restarted during inference");
            if(after>before){phases<<after<<':';for(const auto& light:view.lights_)phases<<static_cast<int>(light.phase(after));phases<<';';}
            if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Delayed policy did not make progress");
            if(view.policyRuntime_.busy())std::this_thread::sleep_for(std::chrono::milliseconds(1));
        }
        view.clockMode_=1;view.stepBatch_.request(2.);const double manualStart=view.simulation_.seconds();
        while(view.stepBatch_.active()){
            render(view);if(view.policyRuntime_.busy())std::this_thread::sleep_for(std::chrono::milliseconds(1));
            if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Manual step did not finish with delayed inference");
        }
        require(std::abs(view.simulation_.seconds()-manualStart-2.)<1e-7,"Manual step budget was consumed while Python was busy");
        ImGui::NewFrame();ImGui::Begin("Worker status test");ImGui::LogToBuffer();view.policyPanel();
        const std::string text=GImGui->LogBuffer.c_str();ImGui::LogFinish();ImGui::End();ImGui::Render();
        require(text.find("Python worker: connected")!=std::string::npos && text.find("Inferences:")!=std::string::npos,"Worker connection/latency diagnostics missing");
        require(text.find("Policy worker is busy...")==std::string::npos,"Busy inference still inserts/removes a status row");
        const auto waits=view.simulation_.stopStatistics();std::ofstream out(std::filesystem::u8path(report));out<<std::setprecision(17);
        out<<"{\"advanced_while_pending_s\":"<<pendingAdvance<<",\"time\":"<<view.simulation_.seconds()<<",\"arrivals\":"<<view.simulation_.completed()
           <<",\"active\":"<<view.simulation_.entities().size()<<",\"mean_stop_s\":"<<waits.meanSeconds<<",\"max_stop_s\":"<<waits.maxSeconds
           <<",\"observed_delay_s\":"<<view.trainingSnapshot().observedDelay<<",\"phases\":\""<<phases.str()<<"\"}\n";
        view.stopPolicy();view.policyRuntime_.shutdown();
    }
    static void groupObservations(SimulationView& view){
        view.cancelEditorAction();view.running_=false;view.automatic_=false;view.graph_={};view.lights_.clear();
        view.source_=Map(250,150,std::vector<Tile>(37500,Tile::Road));
        for(int group=0;group<4;++group)for(int camera=0;camera<2;++camera){
            TrafficLight light;light.id=1+2*group+camera;const double x=80+100*camera,y=25+30*group;
            light.a={x,y-4};light.b={x,y+4};light.outDirection={1,0};light.trJunction=0;light.trGroup=group;
            view.lights_.push_back(light);
        }
        view.reset();view.workspace_=6;
        for(int group=0;group<4;++group)require(view.simulation_.spawnAt({70.,25.+30*group},{100.,25.+30*group},VehicleKind::Car,0),"Group density fixture could not insert a vehicle");
        view.pollPolicy(false);
        require(view.policyGroupObservation_.density.size()==4 && view.policyRegions_.size()==8,"Four-group/eight-camera observations were truncated");
        for(int group=0;group<4;++group)require(view.policyGroupObservation_.mask[group] && view.policyGroupObservation_.density[group]>0,"Configured group has no density measurement");
        const auto legacy=observeSignals(view.lights_,view.simulation_.entities(),view.policyRegions_);
        require(view.policyObservation_.density==legacy.density && view.policyObservation_.mask==legacy.mask,"Group display changed the legacy two-group policy inputs");
        auto panel=[&](){ImGui::NewFrame();ImGui::Begin("Group observations test");ImGui::GetStateStorage()->SetInt(ImGui::GetID("Live policy observations"),1);ImGui::LogToBuffer();view.policyPanel();const std::string text=GImGui->LogBuffer.c_str();ImGui::LogFinish();ImGui::End();ImGui::Render();return text;};
        auto text=panel();require(text.find("Configured groups: 4")!=std::string::npos,"Panel does not identify the configured group count");
        for(int group=1;group<=4;++group)require(text.find("Group "+std::to_string(group)+":")!=std::string::npos,"A configured density group is missing from the panel");
        view.lights_.back().trGroup=5;view.simulation_.setTrafficLights(view.lights_);view.pollPolicy(false);text=panel();
        require(view.policyGroupObservation_.density.size()==6 && !view.policyGroupObservation_.mask[4] && view.policyGroupObservation_.mask[5],"Sparse groups were renumbered or omitted");
        require(text.find("Group 6:")!=std::string::npos && text.find("No enabled observation areas assigned")!=std::string::npos,"Panel hides sparse/inactive observation slots");
    }
    static void configuration(SimulationView& view){
        loadEditorFixture(view);view.running_=false;view.cancelEditorAction();view.seed_=918;view.maximumVehicles_=77;view.automatic_=true;
        for(int lane=0;lane<3;++lane)view.graph_.setLaneTurnRule(1,{0,lane,{{3,{lane}}}});
        for(int lane=0;lane<4;++lane)view.graph_.setLaneTurnRule(3,{1,lane,{{3,{lane}}}});
        require(view.graph_.missingLaneExits().empty(),"Configuration fixture has incomplete lane exits");
        view.lights_=roadSignalTimers(view.graph_,{},0,1,{2,5,7});
        for(std::size_t g=0;g<view.lights_.size();++g){auto& l=view.lights_[g];l.trJunction=0;l.trGroup=static_cast<int>(g);l.trSeconds=3;l.tgSeconds=2;l.greenSeconds=12;}
        view.simulation_.setTrafficLights(view.lights_);view.lights_=view.simulation_.trafficLights();view.policyRegions_=defaultSignalRegions(view.lights_);
        for(auto& r:view.policyRegions_){r.depth=73;r.width=17;}
        view.routing_.congestionWeight=2.4;view.flow_.lateralResolution=.7;view.flow_.lateralGap=.12;
        view.stuckVehicleSettings_.junctionTimeoutSeconds=73;view.gridlockEscape_.afterSeconds=29;
        view.queueConfig_={18,50,80,.08,false};view.demandConfig_={525,.02,.8,7,32,.24};
        view.trainingSeparateCameras_=false;view.trainingGroupOrder_=GroupOrder::Fixed;view.trainingMaxRedEnabled_=false;view.trainingTg_=8.9;view.trainingTr_=4.5;view.trainingYellow_=1.7;view.trainingMinGreen_=2.1;
        view.trainingRandomActions_=false;view.trainingRandomSpawns_=false;view.trainingAppend_=false;view.trainingEpisodes_={true,true,true,123.4,12,34};view.trainingEpisodes_.randomizeSpeedFactor=true;view.trainingEpisodes_.minimumSpeedFactor=.9;view.trainingEpisodes_.maximumSpeedFactor=1.1;
        view.testConfig_.repeats=3;view.testConfig_.seed=23;view.testConfig_.duration=1234;view.testConfig_.completedTarget=555;
        view.clockMode_=1;view.timeScale_=3.7f;view.manualStepSeconds_=2.5f;view.mapZoom_=1.8f;view.mapPan_={-12,32};view.workspace_=10;
        view.profiles_[2].length={5.7,.33};view.profiles_[2].motion={9.2,2.1,2.7,.45};
        const std::array<double,vehicleKindCount> shares{10,20,30,20,20};
        for(int i=0;i<vehicleKindCount;++i){view.profiles_[i].weight=shares[i];view.spawnMix_[i]=static_cast<float>(shares[i]);}
        view.spawnMix_[0]=11;view.spawnMixDirty_=true;view.reset();view.policyRegions_=defaultSignalRegions(view.lights_);for(auto& r:view.policyRegions_){r.depth=73;r.width=17;}
        std::snprintf(view.mapPath_,sizeof(view.mapPath_),"Z:/unavailable/map.png");std::snprintf(view.laneFile_,sizeof(view.laneFile_),"Z:/unavailable/network.nodes");
        const auto folder=std::filesystem::temp_directory_path()/std::filesystem::u8path("traffic-ui-config-"+newSimulationRunId());
        const auto file=folder/"original.traffic",moved=folder/"portable"/std::filesystem::u8path(u8"giao thông.traffic");
        view.saveConfiguration(file.u8string());const auto saved=loadConfigurationBundle(file.u8string());const auto pixels=view.source_.tiles;const auto engine=view.engine_;
        std::filesystem::create_directories(moved.parent_path());std::filesystem::rename(file,moved);
        view.seed_=1;view.maximumVehicles_=2;view.profiles_=defaultProfiles();view.graph_={};view.lights_.clear();view.policyRegions_.clear();view.source_.tiles.assign(view.source_.tiles.size(),Tile::Wall);
        view.trainingSeparateCameras_=true;view.trainingGroupOrder_=GroupOrder::Free;view.trainingMaxRedEnabled_=true;view.queueConfig_={10,20,25,.05,false};view.workspace_=0;
        view.loadConfiguration(moved.u8string());
        require(view.trainingEpisodes_.automaticReset && view.trainingEpisodes_.randomizeVehicleLimit && view.trainingEpisodes_.randomizeSeed && view.trainingEpisodes_.randomizeSpeedFactor && view.trainingEpisodes_.minimumSpeedFactor==.9 && view.trainingEpisodes_.maximumSpeedFactor==1.1 && view.trainingEpisodes_.duration==123.4 && view.trainingEpisodes_.minimumVehicles==12 && view.trainingEpisodes_.maximumVehicles==34,"Training episode settings did not survive configuration load");
        require(view.trainingGroupOrder_==GroupOrder::Fixed && !view.trainingSeparateCameras_,"Group order or camera mode did not survive configuration load");
        require(view.engine_==engine && view.engineReady_ && !view.running_ && view.simulation_.seconds()==0,"Setup did not restore its backend as a paused fresh run");
        require(view.source_.tiles==pixels && view.seed_==918 && view.maximumVehicles_==77,"Embedded map/seed/population did not round-trip");
        require(view.simulation_.spawnPercentages()==shares && view.spawnMix_[0]==11 && view.spawnMixDirty_,"Applied vehicle mix or pending edits were lost");
        require(view.profiles_[2].length.mean==5.7 && view.profiles_[2].motion.speedStdDev==2.1,"Vehicle random distributions changed");
        require(view.queueConfig_.horizon==80 && !view.trainingMaxRedEnabled_ && view.trainingTg_==8.9 && view.demandConfig_.seed==525,"Training/controller/demand configuration changed");
        require(view.testConfig_.completedTarget==555 && view.testConfig_.repeats==3 && view.mapPan_.x==-12,"Test or view configuration changed");
        const auto second=folder/"round-trip.traffic";view.saveConfiguration(second.u8string());
        require(loadConfigurationBundle(second.u8string())==saved,"Complete configuration did not round-trip exactly");
        auto legacy=saved;auto& legacySettings=legacy["settings"];const auto orderKey=legacySettings.find("trainingGroupOrder_ ");require(orderKey!=std::string::npos,"Missing group-order configuration field");
        legacySettings.erase(orderKey,legacySettings.find('\n',orderKey)-orderKey+1);
        for(const auto* name:{"automaticReset","randomizeVehicleLimit","randomizeSeed","duration","minimumVehicles","maximumVehicles","randomizeSpeedFactor","minimumSpeedFactor","maximumSpeedFactor"}){const auto start=legacySettings.find(std::string("trainingEpisodes_.")+name+" ");require(start!=std::string::npos,"Missing episode configuration field");legacySettings.erase(start,legacySettings.find('\n',start)-start+1);}
        const auto legacyFile=folder/"legacy.traffic";saveConfigurationBundle(legacyFile.u8string(),legacy);view.loadConfiguration(legacyFile.u8string());
        require(view.trainingGroupOrder_==GroupOrder::Free && !view.trainingEpisodes_.automaticReset && !view.trainingEpisodes_.randomizeVehicleLimit && !view.trainingEpisodes_.randomizeSeed && view.trainingEpisodes_.duration==600,"Older configurations did not retain manual recording/free-order behavior");view.loadConfiguration(moved.u8string());
        // Opening from the command line uses the same embedded assets.
        {SimulationView direct(moved.u8string().c_str());require(direct.engineReady_ && direct.seed_==918 && direct.source_.tiles==pixels && !direct.running_,"Configuration startup argument was treated as a PNG");}
        auto broken=saved;const auto key=broken["settings"].find("seed_ ");require(key!=std::string::npos,"Missing test seed field");
        const auto end=broken["settings"].find('\n',key);broken["settings"].replace(key,end-key,"seed_ \"invalid\"");
        const auto invalid=folder/"invalid.traffic";saveConfigurationBundle(invalid.u8string(),broken);
        bool rejected=false;try{view.loadConfiguration(invalid.u8string());}catch(const std::exception&){rejected=true;}
        require(rejected && view.seed_==918 && view.source_.tiles==pixels && view.engineReady_,"Malformed setup modified the live scenario");
        const auto scale=view.timeScale_;view.timeScale_=std::numeric_limits<float>::quiet_NaN();rejected=false;
        try{view.saveConfiguration(second.u8string());}catch(const std::exception&){rejected=true;}view.timeScale_=scale;
        require(rejected && loadConfigurationBundle(second.u8string())==saved,"Invalid settings overwrote a valid saved setup");
        if(engine==SimulationEngine::Native){
            for(int tick=0;tick<200;++tick)view.advanceTick(.1);
            const auto first=view.simulation_.entities();const auto spawned=view.spawned_;
            require(spawned>0,"Configuration replay did not generate any vehicles");
            view.loadConfiguration(moved.u8string());for(int tick=0;tick<200;++tick)view.advanceTick(.1);
            require(view.spawned_==spawned && view.simulation_.entities().size()==first.size(),"Saved seed did not reproduce generated traffic");
            for(std::size_t i=0;i<first.size();++i){const auto& a=first[i];const auto& b=view.simulation_.entities()[i];require(a.kind==b.kind && std::abs(a.center.x-b.center.x)<1e-7 && std::abs(a.center.y-b.center.y)<1e-7 && a.length==b.length && a.width==b.width,"Saved seed/distributions changed generated vehicle properties or motion");}
            auto failedPolicy=saved;
            auto setting=[&](const std::string& name,const std::string& value){auto& text=failedPolicy["settings"];const auto start=text.find(name+" "),finish=text.find('\n',start);require(start!=std::string::npos,"Missing configuration test field");std::ostringstream line;line<<name<<' '<<std::quoted(value);text.replace(start,finish-start,line.str());};
            setting("policy.loaded","1");setting("policy.enabled","1");setting("policyPython_",(folder/"missing"/"python.exe").u8string());
            failedPolicy["settings"]+="model.filename \"test.pt\"\n";failedPolicy["model"]="dummy";
            const auto missingRuntime=folder/"missing-runtime.traffic";saveConfigurationBundle(missingRuntime.u8string(),failedPolicy);view.loadConfiguration(missingRuntime.u8string());
            const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(5);
            while(view.configurationPolicyPending_ || view.policyRuntime_.busy()){render(view);if(std::chrono::steady_clock::now()>until)throw std::runtime_error("Failed policy left configuration loading stuck");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
            require(!view.policyHoldEnabled_ && !view.running_ && view.engineReady_,"Missing policy runtime advanced or destroyed the restored setup");view.loadConfiguration(moved.u8string());
        }
        view.workspace_=10;ImGui::NewFrame();ImGui::LogToBuffer();view.frame(0);const std::string text=GImGui->LogBuffer.c_str();ImGui::LogFinish();ImGui::Render();
        require(text.find("Save current configuration")!=std::string::npos && text.find("Load configuration")!=std::string::npos,"Configuration section is missing save/load controls");
    }
    static void testingFixture(SimulationView& view){
        view.cancelEditorAction();view.running_=false;view.lights_.clear();view.graph_={};view.graph_.explicitDestinations=true;
        for(Vec2 point:std::vector<Vec2>{{10,30},{210,30},{10,50},{210,50}})view.graph_.addNode(point);
        view.graph_.nodes[0].spawn=view.graph_.nodes[2].spawn=true;view.graph_.nodes[0].rate=2;view.graph_.nodes[2].rate=4;
        view.graph_.nodes[1].destination=view.graph_.nodes[3].destination=true;
        view.graph_.connect(0,1,4,10);view.graph_.connect(2,3,4,10);for(auto& road:view.graph_.connections)road.roadType=1;
        view.source_=Map(220,80,std::vector<Tile>(17600,Tile::Road));view.reset();view.workspace_=9;
    }
    static void pumpTests(SimulationView& view){
        int ticks=0;auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(40);
        while(view.testActive_){
            if(view.testNextTrial_)view.beginTestTrial();
            view.advanceTick(.1);
            if(view.policyRuntime_.busy())std::this_thread::sleep_for(std::chrono::milliseconds(1));
            if(++ticks>20000 || std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Test runner did not stop");
        }
    }
    static void testing(SimulationView& view){
        testingFixture(view);require(view.engineReady_,"Testing engine unavailable");
        view.seed_=17;view.maximumVehicles_=77;view.automatic_=true;
        view.testConfig_.duration=1.05;view.testConfig_.repeats=2;view.testConfig_.seed=71;view.testConfig_.maximumVehicles=1;
        view.testConfig_.peakMinimum=view.testConfig_.peakMaximum=40;view.testConfig_.rateInterval=.2;
        view.startTesting();render(view);pumpTests(view);
        require(view.testResults_.size()==2 && !view.running_,"Repeated tests did not retain both runs or pause");
        const double duration=view.engine_==SimulationEngine::Sumo?1.1:1.05;
        for(int i=0;i<2;++i){const auto& row=view.testResults_[i];require(row.seed==71+i && std::abs(row.seconds-duration)<1e-7 && row.reason=="Time limit","Time limit or repeat seed incorrect");require(row.peakPopulation==1 && row.offered>row.inserted && row.inserted==1,"Vehicle cap or offered/inserted accounting failed");}
        require(view.graph_.nodes[0].rate==2 && view.graph_.nodes[2].rate==4 && view.seed_==17 && view.maximumVehicles_==77 && view.automatic_,"Test changed authored spawn rates or settings");
        view.reset();require(view.testResults_.size()==2,"Reset erased session results");
        view.testConfig_.repeats=1;view.testConfig_.stop=TestStop::Completed;view.testConfig_.completedTarget=1;
        view.startTesting();pumpTests(view);require(view.testResults_.size()==3 && view.testResults_.back().reason=="Completed vehicle target" && view.testResults_.back().completed>=1,"Completed-vehicle stop failed");
        view.testConfig_.stop=TestStop::Time;view.startTesting();view.advanceTick(.1);view.stopTesting("Stopped by user");
        require(view.testResults_.size()==4 && view.testResults_.back().reason=="Stopped by user","Stopping discarded partial results");
        const auto path=std::filesystem::current_path()/("testing-session-"+newSimulationRunId()+".csv");std::snprintf(view.testResultsPath_,sizeof(view.testResultsPath_),"%s",path.u8string().c_str());
        view.exportTestResults();require(std::filesystem::exists(path),"Test results CSV was not created");auto size=std::filesystem::file_size(path);view.exportTestResults();require(std::filesystem::file_size(path)==size,"Test export duplicated saved runs");
        std::ifstream in(path);std::string line;int rows=0;while(std::getline(in,line))++rows;in.close();require(rows==5,"Test CSV lost result rows");std::filesystem::remove(path);
        view.workspace_=8;render(view);view.workspace_=9;render(view);
    }
    static void pairedTesting(SimulationView& view){
        const auto first=view.testResults_.size();
        auto signals=view.lights_;const auto regions=view.policyRegions_;testingFixture(view);
        for(std::size_t g=0;g<signals.size();++g){auto& light=signals[g];const double x=65+65*(g%2),y=g<2?30:50;light.a={x,y-2};light.b={x,y+2};light.outDirection={1,0};}
        view.lights_=signals;view.policyRegions_=regions;view.simulation_.setTrafficLights(signals);
        view.testConfig_.controller=TestController::Paired;view.testConfig_.duration=12;view.testConfig_.repeats=2;view.testConfig_.maximumVehicles=2;view.testConfig_.peakMinimum=2;view.testConfig_.peakMaximum=4;view.testConfig_.rateInterval=.5;
        view.startTesting();pumpTests(view);
        require(view.testResults_.size()==first+4,"Paired runner lost trials");
        for(std::size_t i=first;i<first+4;i+=2){const auto& fixed=view.testResults_[i];const auto& rl=view.testResults_[i+1];require(fixed.controller=="Fixed time" && rl.controller=="RL" && fixed.seed==rl.seed && fixed.offered==rl.offered,"Paired controllers did not share offered traffic");require(std::abs(fixed.seconds-12)<1e-7 && std::abs(rl.seconds-12)<1e-7 && fixed.peakPopulation<=2 && rl.peakPopulation<=2,"Paired limits failed");}
        require(!view.policyHoldEnabled_ && !view.holdTiming_.active(),"Paired test left RL control enabled");view.workspace_=8;render(view);
    }
    static void laneTimers(SimulationView& view){
        loadEditorFixture(view);view.selectedNode_=1;view.signalRoad_=0;
        view.lights_=roadSignalTimers(view.graph_,{},0,1,{2,5,7});
        view.simulation_.setTrafficLights(view.lights_);view.lights_=view.simulation_.trafficLights();view.selectedLight_=0;
        auto identity=view.lights_[0].id;view.lights_[0].outDirection=view.lights_[0].outDirection*-1;view.syncSignalMask();
        require(view.lights_[0].controlledDirection().x>.99 && view.lights_[0].id==identity,"Road-light refit did not restore incoming direction while preserving identity");
        auto panel=[&](){ImGui::NewFrame();ImGui::Begin("Road timer test");view.roadSignalPopup();ImGui::End();ImGui::Render();};
        panel();
        require(view.signalTimerCount_==3 && view.signalFirstEnd_==2 && view.signalSecondEnd_==5,"Road timer controls did not load saved lane boundaries");
        view.signalFirstEnd_=100;view.signalSecondEnd_=-1;panel();
        require(view.signalFirstEnd_==5 && view.signalSecondEnd_==6,"Road timer controls allowed empty or overlapping lane groups");
        view.signalTimerCount_=2;panel();require(view.signalTimerCount_==2,"Road timer controls did not accept two timers");
        view.workspace_=2;render(view);
        view.reset();require(view.signalDraftRoad_==-1,"Reset kept a stale road timer draft");
    }
    static void normalTr(SimulationView& view){
        loadEditorFixture(view);view.workspace_=2;view.automatic_=false;view.laneExitsReady_=true;
        TrafficLight west;west.id=1;west.a={180,235};west.b={180,265};west.outDirection={1,0};west.anchorNode=1;
        auto east=west;east.id=2;east.a.x=east.b.x=320;east.outDirection={-1,0};
        auto north=west;north.id=3;north.a={235,180};north.b={265,180};north.outDirection={0,1};
        auto south=north;south.id=4;south.a.y=south.b.y=320;south.outDirection={0,-1};
        view.lights_={west,east,north,south};view.selectedLight_=0;view.simulation_.setTrafficLights(view.lights_);view.linkConnectedLights(1);view.applyNormalTr(1,20);render(view);
        require(!view.running_,"Applying normal Tr did not pause traffic");
        for(const auto& light:view.simulation_.trafficLights())require(light.normalTr.active && light.trSeconds==20,"Shared Tr did not include every connected light");
        require(view.lights_[0].trGroup==view.lights_[1].trGroup && view.lights_[0].trGroup!=view.lights_[2].trGroup,"Normal Tr did not group opposing approaches");
        for(int i=0;i<50;++i)view.advanceTick(.1);auto before=view.simulation_.trafficLights()[0].trRemaining(view.simulation_.seconds());render(view);
        require(before>0 && std::abs(view.simulation_.trafficLights()[0].trRemaining(view.simulation_.seconds())-before)<1e-6,"Rendering normal Tr restarted the clearance clock");
        view.applyNormalTr(1,0);render(view);for(const auto& light:view.simulation_.trafficLights())require(!light.normalTr.active && light.redSeconds==west.redSeconds,"Disabling Tr did not restore independent manual timings");
        view.setNormalLightGroup(1,-1,0);view.setNormalLightGroup(2,1,0);view.applyNormalTr(1,7);render(view);
        require(view.lights_[1].trJunction==-1 && !view.lights_[1].normalTr.active,"Applying shared Tr relinked an explicitly independent light");
        require(view.lights_[2].trGroup==0 && view.lights_[2].normalTr.greenStart==view.lights_[0].normalTr.greenStart,"Manual group assignment was replaced by direction-based grouping");
        view.setNormalLightGroup(1,1,1);require(view.lights_[1].trSeconds==7 && view.lights_[1].normalTr.active,"Joining an active cycle did not inherit its Tr");
        view.setNormalLightGroup(1,-1,0);
        for(int frame=0;frame<3;++frame){ImGui::NewFrame();ImGui::Begin("Light popup test");ImGui::OpenPopup("Traffic light settings");view.lightPopup();ImGui::End();ImGui::Render();}
        auto& stack=ImGui::GetCurrentContext()->OpenPopupStack;auto* popup=stack.empty()?nullptr:stack.back().Window;require(popup && popup->Active,"Selecting a light did not render its group popup");
        require(ImGui::TableFindByID(popup->GetID("Linked members")),"Light popup has no editable group membership table");
        view.simulation_.saveTrafficLights("ui-linked-groups.signals");view.simulation_.loadTrafficLights("ui-linked-groups.signals");
        require(view.simulation_.trafficLights()[1].trJunction==-1 && view.simulation_.trafficLights()[2].trGroup==0 && view.simulation_.trafficLights()[0].trSeconds==7,"Explicit group membership did not persist");
        view.setNormalLightGroup(1,1,2);view.setNormalLightGroup(2,1,5);render(view);
        require(view.normalGroupChoices_[1]>=6,"Group picker did not expose saved groups above two");
        require(view.lights_[1].normalTr.greenStart<view.lights_[2].normalTr.greenStart,"Additional groups did not run in number order");
        auto saved=view.lights_[2].trGroup;view.linkConnectedLights(1);
        require(view.lights_[2].trGroup==saved,"Link connected lights replaced a manually assigned extra group");
        auto tr=view.lights_[0].trSeconds;
        view.setNormalGroupTiming(1,0,view.lights_[0].greenSeconds,view.lights_[0].yellowSeconds,view.lights_[0].redSeconds,17);
        view.setNormalLightGroup(1,1,0);
        require(view.lights_[0].offsetSeconds==17 && view.lights_[1].offsetSeconds==17 && view.lights_[0].trSeconds==tr,"Group timing failed to synchronize offsets or changed Tr");
        auto currentEpoch=view.lights_[0].normalTr.epoch;
        view.setNormalGroupTiming(1,0,view.lights_[0].greenSeconds,view.lights_[0].yellowSeconds,view.lights_[0].redSeconds,9);
        require(view.lights_[0].offsetSeconds==9 && view.lights_[1].offsetSeconds==9 && view.lights_[0].normalTr.epoch==currentEpoch,"Group offset edit changed the clock or missed a group member");
        for(int i=0;i<4;++i){view.lights_[i].trGroup=i;view.lights_[i].offsetSeconds=i*11;}
        for(int i=0;i<4;++i){auto extra=view.lights_[i];extra.id=100+i;view.lights_.push_back(extra);}
        view.simulation_.setTrafficLights(view.lights_);view.running_=true;view.applyFixedNormalCycle(1,6,2,3);
        require(!view.running_,"Applying fixed rotation did not pause traffic");
        for(const auto& l:view.lights_)require(l.greenSeconds==6 && l.yellowSeconds==2 && l.trSeconds==3 && l.normalTr.cycle==44,"Fixed rotation did not set every group and physical light");
        double start=view.lights_[0].normalTr.epoch+view.lights_[0].normalTr.guard;
        for(int group=0;group<4;++group)for(const auto& l:view.lights_)require((l.phase(start+group*11+4)==LightPhase::Green)==(l.trGroup==group),"Fixed-time UI allowed overlapping groups or respected independent offsets");
        view.simulation_.saveTrafficLights("ui-fixed-rotation.signals");view.simulation_.loadTrafficLights("ui-fixed-rotation.signals");
        require(view.simulation_.trafficLights().size()==8 && view.simulation_.trafficLights()[7].trGroup==3 && view.simulation_.trafficLights()[7].normalTr.cycle==44,"Fixed multi-group cycle did not survive save/load");
        view.applyFixedNormalCycle(1,6,2,3,5);
        for(const auto& l:view.lights_)require(l.tgSeconds==5 && l.normalTr.green==11 && l.normalTr.cycle==64,"Fixed-time UI did not apply Tg to every group member");
        ImGui::NewFrame();ImGui::LogToBuffer();view.frame(0);const std::string rotationText=GImGui->LogBuffer.c_str();ImGui::LogFinish();ImGui::Render();
        const auto rotationSection=rotationText.find("Fixed-time group rotation"),tgField=rotationText.find("Tg: green countdown before yellow (s)");
        require(rotationSection!=std::string::npos && tgField!=std::string::npos && tgField>rotationSection,"Tg control is missing inside fixed-time group rotation");
        view.setNormalLightGroup(7,-1,3);view.setNormalLightGroup(7,1,3);require(view.lights_[7].tgSeconds==5,"Joining a fixed rotation lost its mandatory Tg");
        view.applyNormalTr(1,3,7);for(const auto& l:view.lights_)require(l.tgSeconds==7 && l.normalTr.cycle==72,"Individual group cycle did not apply Tg");
        render(view);
    }
    static void deleteVehicle(SimulationView& view){
        view.source_=Map(100,60,std::vector<Tile>(6000,Tile::Road));view.graph_={};view.lights_.clear();view.reset();view.running_=false;view.automatic_=false;
        require(view.simulation_.spawnAt({10,20},{80,20},VehicleKind::Car,0) && view.simulation_.spawnAt({10,40},{80,40},VehicleKind::Car,0),"Delete UI fixture failed to spawn");
        view.selected_=view.simulation_.entities().front().id;auto survivor=view.simulation_.entities().back().id;view.showInspector_=true;render(view);
        auto& io=ImGui::GetIO();view.running_=true;io.AddKeyEvent(ImGuiKey_Delete,true);render(view);io.AddKeyEvent(ImGuiKey_Delete,false);render(view);
        require(view.simulation_.completed()==1 && view.simulation_.manuallyCompleted()==1 && !view.selected_,"Delete key did not complete and deselect the chosen trip");
        require(view.running_ && view.simulation_.seconds()==0 && view.simulation_.entities().size()==1 && view.simulation_.entities().front().id==survivor,"Delete key changed playback, time or another vehicle");
        view.selected_=survivor;char text[64]="Editing notes";
        auto textFrame=[&](bool focus){ImGui::NewFrame();view.frame(0);ImGui::SetNextWindowPos(ImVec2(400,120),ImGuiCond_Always);ImGui::SetNextWindowSize(ImVec2(350,120),ImGuiCond_Always);if(focus)ImGui::SetNextWindowFocus();ImGui::Begin("Deletion text guard");if(focus)ImGui::SetKeyboardFocusHere();ImGui::InputText("Notes",text,sizeof(text));ImGui::End();ImGui::Render();};
        textFrame(true);textFrame(true);textFrame(false);require(io.WantTextInput,"Text guard fixture did not focus its input");
        io.AddKeyEvent(ImGuiKey_Delete,true);textFrame(false);io.AddKeyEvent(ImGuiKey_Delete,false);textFrame(false);
        require(view.simulation_.completed()==1 && view.selected_==survivor,"Delete in a text field deleted a vehicle");
        ImGui::ClearActiveID();render(view);view.deleteSelectedVehicle();render(view);
        require(view.simulation_.completed()==2 && view.simulation_.manuallyCompleted()==2 && view.simulation_.entities().empty() && !view.selected_,"Inspector deletion did not complete the remaining trip");
    }
    static void greenCompletion(SimulationView& view){
        loadEditorFixture(view);view.running_=false;view.workspace_=2;
        auto geometry=roadSignalAtNode(view.graph_,0,1);view.addLight(geometry.a,geometry.b,false,{},{},geometry.outDirection,1);
        auto& light=view.lights_.back();int junction=connectedSignalJunction(view.graph_,light);require(junction==1,"Signal UI did not find its connected junction");
        view.setGreenCompletionTarget(light,junction);light.completeJunctionOnGreen=true;view.simulation_.setTrafficLights(view.lights_);render(view);
        require(view.simulation_.trafficLights().back().completeJunctionOnGreen && light.completionRadius>0,"Signal UI did not apply completion region");
        view.workspace_=8;render(view);
    }
    static void results(SimulationView& view){
        view.running_=false;view.workspace_=8;render(view);
        auto id=view.resultRunId_;auto actualSeed=view.runSeed_;view.seed_=actualSeed+10;
        auto snapshot=view.resultSnapshot();
        auto field=[&](const SimulationResult& r,const std::string& key){for(std::size_t i=0;i<r.columns.size();++i)if(r.columns[i]==key)return r.values[i];throw std::runtime_error("Results field missing");};
        require(field(snapshot,"seed")==std::to_string(actualSeed),"Export used the edited seed before a reset");
        auto file=std::filesystem::temp_directory_path()/("traffic-ui-results-"+newSimulationRunId()+".csv");
        std::snprintf(view.resultsPath_,sizeof(view.resultsPath_),"%s",file.u8string().c_str());
        std::snprintf(view.resultLabel_,sizeof(view.resultLabel_),"%s","Baseline");view.saveResult();
        require(view.resultsStatus_.find("Saved one snapshot")==0,"Results panel did not save");
        require(view.resultRunId_==id && !view.running_,"Saving changed run identity or playback");
        view.reset();view.running_=false;view.workspace_=8;
        require(view.resultRunId_!=id && view.runSeed_==view.seed_,"Reset did not assign a new result run and seed");
        std::snprintf(view.resultLabel_,sizeof(view.resultLabel_),"%s","Overlap enabled");view.gridlockEscape_.allowOverlap=true;view.simulation_.setGridlockEscapeSettings(view.gridlockEscape_);view.saveResult();render(view);
        std::ifstream input(file,std::ios::binary);std::string saved{std::istreambuf_iterator<char>(input),{}};input.close();
        require(saved.find("Baseline")!=std::string::npos && saved.find("Overlap enabled")!=std::string::npos,"Saving a second run lost the first result");
        auto header=saved.find("schema_version");require(header==0 && saved.find("schema_version",1)==std::string::npos,"Results repeated CSV header");
        std::filesystem::remove(file);
    }
    static void training(SimulationView& view){
        auto root=std::filesystem::path(TRAFFIC_PROJECT_ROOT)/"tests/fixtures/directional-signals";
        view.source_=Map::fromPng((root/"custom-map.png").string(),1);view.graph_=NodeGraph::load((root/"custom.nodes").string());view.lights_.clear();view.running_=false;view.reset();
        view.simulation_.loadTrafficLights((root/"custom-map.png.signals").string());view.lights_=view.simulation_.trafficLights();view.policyRegions_=defaultSignalRegions(view.lights_);for(auto& region:view.policyRegions_)region.group=1-region.group;
        auto expected=view.policyRegions_;std::vector<double> rates;for(auto& node:view.graph_.nodes)rates.push_back(node.rate);
        auto output=std::filesystem::temp_directory_path()/("traffic-ui-training-"+std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()));std::snprintf(view.trainingDirectory_,sizeof(view.trainingDirectory_),"%s",output.string().c_str());
        view.trainingTg_=7.5;
        for(int workspace:{2,7}){
            view.workspace_=workspace;ImGui::NewFrame();ImGui::LogToBuffer();view.frame(0);
            const std::string text=GImGui->LogBuffer.c_str();ImGui::LogFinish();ImGui::Render();
            require(text.find("Tg countdown (s)")!=std::string::npos,"Countdown control is missing from Traffic lights or Training data");
            require(text.find("7.500")!=std::string::npos && view.trainingTg_==7.5,"Countdown controls do not share the same value");
            if(workspace==7){const auto section=text.find("Hold / switch and final Tr");require(section!=std::string::npos && text.find("Tg countdown (s)",section)!=std::string::npos,"Tg control is missing inside training hold/switch settings");require(text.find("Enforce maximum red before forced switch")!=std::string::npos,"Maximum-red toggle is missing from Training data");require(text.find("Group selection order")!=std::string::npos,"Group order selector is missing from Training data");require(text.find("Separate queue class for each camera")!=std::string::npos,"Separate camera control is missing from Training data");}
        }
        view.trainingTg_=5;
        view.workspace_=7;view.demandConfig_.maximum=.1;view.demandConfig_.minimum=.02;view.demandConfig_.seed=71;view.trainingMaxRed_=10;view.trainingTr_=2;view.trainingYellow_=1;view.trainingMinGreen_=1;view.startTraining();
        require(view.trainingRecorder_.active() && view.holdTiming_.active() && view.randomDemand_.active(),"Training UI did not start recording/control/random demand");
        require(view.policyRegions_[0].group==expected[0].group,"Starting recording discarded edited signal groups");
        render(view);for(int step=0;step<50;++step)view.advanceTick(.1);render(view);
        auto directory=view.trainingRecorder_.directory();view.stopTraining();
        require(!view.holdTiming_.active() && !view.randomDemand_.active() && !view.trainingRecorder_.active(),"Stopping recording left automatic control active");
        for(auto& light:view.lights_)require(!light.externallyControlled,"Stopping recording left externally held phases active");
        for(std::size_t node=0;node<rates.size();++node)require(view.graph_.nodes[node].rate==rates[node],"Random demand did not restore original spawn rates");
        require(std::filesystem::file_size(std::filesystem::path(directory)/"transitions.jsonl")>100,"Training UI did not export transitions");
        auto read=[](const std::filesystem::path& path){std::ifstream in(path,std::ios::binary);return std::string(std::istreambuf_iterator<char>(in),{});};
        auto combined=output/"transitions.jsonl";auto before=read(combined);auto original=read(std::filesystem::u8path(directory)/"transitions.jsonl");
        require(before.find("\"session_id\"")!=std::string::npos,"Training UI did not publish combined transitions");
        view.trainingGroupOrder_=GroupOrder::Fixed;view.demandConfig_.seed=72;view.trainingMaxRedEnabled_=false;view.startTraining();auto secondDirectory=view.trainingRecorder_.directory();
        for(int step=0;step<50;++step)view.advanceTick(.1);view.stopTraining();render(view);
        auto appended=read(combined);require(secondDirectory!=directory && appended.size()>before.size() && appended.substr(0,before.size())==before,"Training UI append overwrote the existing dataset");
        require(read(std::filesystem::u8path(secondDirectory)/"metadata.json").find("\"group_order\":\"fixed\"")!=std::string::npos && read(std::filesystem::u8path(secondDirectory)/"transitions.jsonl").find("\"group_order\":\"fixed\"")!=std::string::npos,"Training UI did not record its fixed group order");
        require(read(std::filesystem::u8path(secondDirectory)/"metadata.json").find("\"max_red_enabled\":false,\"max_red_s\":0")!=std::string::npos,"Training UI did not record the disabled maximum-red toggle");
        require(read(std::filesystem::u8path(directory)/"transitions.jsonl")==original && appended.find("\"seed\":72")!=std::string::npos,"Training UI append lost per-run identity or modified old records");
        for(std::size_t i=0;i<view.lights_.size();++i){view.lights_[i].trJunction=0;view.lights_[i].trGroup=static_cast<int>(i);}
        view.simulation_.setTrafficLights(view.lights_);view.startTraining();view.simulationDisplay_=false;
        auto hiddenStart=view.simulation_.seconds();render(view,.1);require(view.simulation_.seconds()>hiddenStart,"Hidden training display stopped physics");
        require(view.trainingSnapshot().groups.size()==view.lights_.size() && view.holdTiming_.groups().size()==view.lights_.size(),"Training UI collapsed configured groups");
        view.stopTraining();view.simulationDisplay_=true;render(view);
        require(read(combined).find("\"schema\":9")!=std::string::npos && read(combined).find("\"time_since_green_s\":")!=std::string::npos,"Green-history UI recording did not append alongside two-group data");
    }
    static void practicalPolicy(SimulationView& view,const char* python,const char* weights,bool notebook=false,bool cleanupOnly=false,bool testSumo=true){
        if(cleanupOnly)require(view.stuckVehicleSettings_.junctionEnabled && view.stuckVehicleSettings_.junctionTimeoutSeconds==3,"Fresh UI did not default to 3-second open-junction cleanup");
        loadEditorFixture(view);view.automatic_=false;view.workspace_=6;
        TrafficLight west;west.id=1;west.a={180,235};west.b={180,265};west.outDirection={1,0};
        auto east=west;east.id=2;east.a.x=east.b.x=320;east.outDirection={-1,0};
        auto north=west;north.id=3;north.a={235,180};north.b={265,180};north.outDirection={0,1};
        auto south=north;south.id=4;south.a.y=south.b.y=320;south.outDirection={0,-1};
        view.lights_={west,east,north,south};for(int g=0;g<4;++g){view.lights_[g].trJunction=0;view.lights_[g].trGroup=g;}
        view.simulation_.setTrafficLights(view.lights_);view.laneExitsReady_=true;render(view);
        for(auto& region:view.policyRegions_){region.depth=43;region.width=19;}
        render(view);for(const auto& region:view.policyRegions_)require(region.depth==43 && region.width==19,"Linked signal refresh reset edited observation areas");
        view.trainingTg_=5;view.trainingTr_=2;view.trainingYellow_=1;view.trainingMinGreen_=1;
        view.queueConfig_.horizon=notebook?37:41;view.queueConfig_.shortLimit=11;view.queueConfig_.moderateLimit=26;
        view.stuckVehicleSettings_.junctionEnabled=false;view.stuckVehicleSettings_.junctionTimeoutSeconds=77;view.simulation_.setStuckVehicleSettings(view.stuckVehicleSettings_);
        std::snprintf(view.policyPath_,sizeof(view.policyPath_),"%s",weights);std::snprintf(view.policyPython_,sizeof(view.policyPython_),"%s",python);
        view.policyRuntime_.load(python,std::string(TRAFFIC_PROJECT_ROOT)+"/scripts/rl_policy_worker.py",weights,"Auto");
        auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(30);
        while(!view.policyRuntime_.loaded()){render(view);if(!view.policyRuntime_.busy() && !view.policyRuntime_.loaded())throw std::runtime_error(view.policyStatus_);if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Practical UI load timeout");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
        require(view.policyRuntime_.groupedSchema() && view.policyRuntime_.groupCount()==4,"Practical UI lost its four-group contract");
        require(view.stuckVehicleSettings_.junctionEnabled==view.policyRuntime_.contract().removeStoppedOpenJunctions && view.stuckVehicleSettings_.junctionTimeoutSeconds==view.policyRuntime_.contract().openJunctionTimeout,"Weight loading did not restore its open-junction cleanup profile");
        require(view.simulation_.stuckVehicleSettings().junctionEnabled==view.stuckVehicleSettings_.junctionEnabled && view.simulation_.stuckVehicleSettings().junctionTimeoutSeconds==view.stuckVehicleSettings_.junctionTimeoutSeconds,"Weight cleanup profile was not applied to the running simulation");
        if(cleanupOnly){view.policyRuntime_.shutdown();return;}
        if(view.policyRuntime_.contract().timingMask&16)require(view.trainingMaxRedEnabled_==(view.policyRuntime_.contract().maxRed>0),"Policy metadata did not restore maximum-red mode");
        require(view.trainingTg_==5 && view.queueConfig_.horizon==(notebook?37:41) && view.trainingTr_==2,"Policy loading overwrote configured camera or lost timers");
        if(!notebook){view.applyPolicyMetadata(view.policyRuntime_.contract(),false,true);require(view.queueConfig_.horizon==50,"Explicit model camera restore failed");}
        view.queueConfig_.horizon=33;view.queueConfig_.shortLimit=9;view.queueConfig_.moderateLimit=22;
        view.trainingMaxRed_=5;view.trainingMaxRedEnabled_=false;
        render(view);for(const auto& region:view.policyRegions_)require(region.depth==33 && region.width==19,"Grouped camera display differs from inference ROI");
        Entity car;car.id=101;car.center={250,330};car.heading=-1.5707963267948966;car.length=4;car.width=1;car.speed=car.desiredSpeed=0;car.path={car.center,{250,295}};car.pathHeadings={car.heading,car.heading};car.goal=car.path.back();
        const_cast<std::vector<Entity>&>(view.simulation_.entities()).push_back(car);
        view.enableLoadedPolicy();
        require(!view.trainingMaxRedEnabled_,"Enabling policy reset the maximum-red toggle");
        require(view.queueConfig_.horizon==33 && view.queueConfig_.shortLimit==9 && view.queueConfig_.moderateLimit==22,"Enabling policy reset camera edits");
        for(int i=0;i<static_cast<int>(std::ceil((view.trainingYellow_+view.trainingTr_+view.trainingMinGreen_+.5)*10));++i)advancePolicy(view,.1);view.updateTraining();render(view);
        while(view.policyRuntime_.busy()){render(view);if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Practical UI inference timeout");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
        require(view.trainingAction_==3,"Practical four-group request did not reach the UI controller");
        const double remainingTg=view.trainingSnapshot().groups[0].tgCountdown;require(remainingTg>0,"Practical policy skipped Tg");
        const double accepted=view.simulation_.seconds()-(view.trainingTg_-remainingTg);advancePolicy(view,.1);
        bool served=false;
        for(int i=0;i<100;++i){advancePolicy(view,.1);const double now=view.simulation_.seconds();int greens=0;for(const auto& light:view.simulation_.trafficLights())greens+=light.phase(now)==LightPhase::Green;require(greens<=1,"Practical UI allowed conflicting greens");
            if(view.holdTiming_.greenGroup()==3){require(now+1e-6>=accepted+8,"Practical UI shortened Tg/yellow/Tr");served=true;}}
        require(served,"Practical requested green was never served");
        if(notebook){
            const auto setup=std::filesystem::temp_directory_path()/("traffic-policy-setup-"+newSimulationRunId()+".traffic");
            view.stuckVehicleSettings_.junctionTimeoutSeconds=9;view.simulation_.setStuckVehicleSettings(view.stuckVehicleSettings_);
            view.saveConfiguration(setup.u8string());auto packed=loadConfigurationBundle(setup.u8string());
            require(packed.count("model") && packed.count("model.metadata")==static_cast<std::size_t>(std::filesystem::is_regular_file(std::filesystem::u8path(weights).parent_path()/"model_meta.json")),"Configuration did not embed selected weights/metadata");
            auto& settings=packed["settings"];const auto start=settings.find("policyPath_ "),end=settings.find('\n',start);
            require(start!=std::string::npos,"Configuration lost its policy path setting");settings.replace(start,end-start,"policyPath_ \"Z:/unavailable/traffic_policy.pt\"");saveConfigurationBundle(setup.u8string(),packed);
            view.loadConfiguration(setup.u8string());const auto until=std::chrono::steady_clock::now()+std::chrono::seconds(30);
            while(!view.policyRuntime_.loaded() || view.policyRuntime_.busy()){render(view);if(std::chrono::steady_clock::now()>until)throw std::runtime_error("Saved configuration policy restore timed out: "+view.policyStatus_);std::this_thread::sleep_for(std::chrono::milliseconds(5));}
            require(view.policyHoldEnabled_ && !view.running_ && view.simulation_.seconds()==0,"Configuration did not restore enabled policy in a fresh paused setup");
            require(view.queueConfig_.horizon==33 && view.trainingTg_==5 && view.trainingTr_==2 && !view.trainingMaxRedEnabled_,"Policy loading overwrote saved camera/controller overrides");
            require(view.stuckVehicleSettings_.junctionTimeoutSeconds==9 && view.simulation_.stuckVehicleSettings().junctionTimeoutSeconds==9,"Policy restore overwrote the saved cleanup override");
            require(std::string(view.policyPath_)!="Z:/unavailable/traffic_policy.pt" && std::filesystem::is_regular_file(std::filesystem::u8path(view.policyPath_)),"Restored policy still depends on its old file location");
        }
        view.stopPolicy();pairedTesting(view);if(testSumo){view.selectEngine(SimulationEngine::Sumo);pairedTesting(view);}
        require(view.queueConfig_.horizon==33 && view.queueConfig_.shortLimit==9 && view.queueConfig_.moderateLimit==22,"Paired testing reset camera edits");view.policyRuntime_.shutdown();
    }
    static void trainingEpisodes(SimulationView& view,const char* output=nullptr){
        const auto fixture=std::filesystem::path(TRAFFIC_PROJECT_ROOT)/"tests/fixtures/directional-signals";
        view.source_=Map::fromPng((fixture/"custom-map.png").u8string(),1);view.graph_=NodeGraph::load((fixture/"custom.nodes").u8string());view.lights_.clear();view.running_=false;view.reset();
        view.simulation_.loadTrafficLights((fixture/"custom-map.png.signals").u8string());view.lights_=view.simulation_.trafficLights();view.policyRegions_=defaultSignalRegions(view.lights_);
        const auto folder=output?std::filesystem::u8path(output):std::filesystem::temp_directory_path()/("traffic-training-episodes-"+newSimulationRunId());
        std::snprintf(view.trainingDirectory_,sizeof(view.trainingDirectory_),"%s",folder.u8string().c_str());view.trainingAppend_=false;view.maximumVehicles_=13;view.automatic_=false;
        view.trainingMaxRedEnabled_=false;view.trainingTr_=2;view.trainingYellow_=1;view.trainingMinGreen_=1;view.demandConfig_.seed=321;view.demandConfig_.minimum=view.demandConfig_.maximum=3;view.demandConfig_.zeroProbability=0;
        view.trainingEpisodes_={true,true,true,1.25,3,7};view.trainingEpisodes_.randomizeSpeedFactor=true;view.trainingEpisodes_.minimumSpeedFactor=view.trainingEpisodes_.maximumSpeedFactor=1.25;TrainingEpisodeSequence expected;expected.begin(view.trainingEpisodes_,321,13);
        auto choice=expected.next();view.startTraining();
        require(view.trainingEpisode_.seed==choice.seed && view.maximumVehicles_==choice.maximumVehicles && view.runSeed_==static_cast<int>(choice.seed),"First episode did not use the sampled seed/limit");
        require(view.trainingEpisode_.speedFactor==1.25 && view.simulation_.profile(VehicleKind::Car).motion.speedMean==view.profiles_[2].motion.speedMean*1.25,"Episode did not apply the effective speed recipe");
        const auto first=view.trainingRecorder_.directory();const auto firstSeed=choice.seed;
        for(int i=0;i<100 && view.trainingEpisode_.index==1;++i){view.advanceTick(.1);require(view.simulation_.entities().size()+(view.sumo_?view.sumo_->pending():0)<=static_cast<std::size_t>(view.maximumVehicles_),"Training exceeded its episode vehicle limit");}
        choice=expected.next();require(view.trainingEpisode_.index==2 && view.trainingRecorder_.active() && view.trainingBatchActive_,"Automatic reset did not restart recording");
        require(view.simulation_.seconds()==0 && view.elapsed_==0 && view.simulation_.entities().empty() && (!view.sumo_ || !view.sumo_->pending()),"Episode reset retained traffic or clocks");
        require(view.trainingEpisode_.seed==choice.seed && view.maximumVehicles_==choice.maximumVehicles && choice.seed!=firstSeed && view.demandConfig_.seed==321,"Reset did not apply the next variables or changed the starting seed");
        require(view.trainingEpisode_.speedFactor==1.25 && view.simulation_.profile(VehicleKind::Car).motion.speedMean==view.profiles_[2].motion.speedMean*1.25,"Speed factors compounded across resets");
        auto read=[](const auto& path){std::ifstream in(path,std::ios::binary);return std::string(std::istreambuf_iterator<char>(in),{});};
        const auto original=read(std::filesystem::u8path(first)/"transitions.jsonl");require(original.find("\"done\":true")!=std::string::npos && !original.empty(),"Old episode was not terminated before restart");
        view.running_=false;view.restartTrainingEpisode();choice=expected.next();
        require(!view.running_ && view.trainingEpisode_.index==3 && view.trainingEpisode_.seed==choice.seed && view.simulation_.seconds()==0,"Paused manual episode reset did not preserve pause or randomize variables");
        view.stopTraining();require(!view.trainingBatchActive_,"Stop left automatic resets enabled");const auto index=view.trainingEpisode_.index;view.advanceTick(.1);require(view.trainingEpisode_.index==index && !view.trainingRecorder_.active(),"Stopped recording restarted automatically");
        require(read(std::filesystem::u8path(first)/"transitions.jsonl")==original,"Later episode replaced the first run");
        view.trainingEpisodes_.automaticReset=false;view.trainingEpisodes_.randomizeSeed=false;view.trainingAppend_=true;view.startTraining();view.advanceTick(.1);view.restartTrainingEpisode();
        require(view.trainingEpisode_.seed==321 && view.runSeed_==321 && view.maximumVehicles_>=3 && view.maximumVehicles_<=7,"Disabling randomized seeds did not keep the chosen seed");
        view.stopTraining();view.workspace_=7;render(view);ImGui::NewFrame();ImGui::Begin("Episode settings test");ImGui::GetStateStorage()->SetInt(ImGui::GetID("Vehicle speed sampling"),1);ImGui::LogToBuffer();view.trainingPanel();const std::string text=GImGui->LogBuffer.c_str();ImGui::LogFinish();ImGui::End();ImGui::Render();
        require(text.find("Randomize maximum vehicles per episode")!=std::string::npos && text.find("Randomize seed on each training reset")!=std::string::npos,"Episode randomization controls are missing");require(text.find("Vehicle speed sampling")!=std::string::npos && text.find("Randomize speed factor per episode")!=std::string::npos,"Speed controls are missing from Training data");
        std::cout<<"Episode dataset: "<<folder.u8string()<<'\n';
    }
    static void cameraPolicy(SimulationView& view,const char* python,const char* weights){
        const auto root=std::filesystem::path(TRAFFIC_PROJECT_ROOT)/"tests/fixtures/native-camera-groups";
        view.source_=Map::fromPng((root/"map.png").u8string(),1);view.graph_=NodeGraph::load((root/"network.nodes").u8string());view.lights_.clear();view.running_=false;view.reset();
        view.simulation_.loadTrafficLights((root/"network.nodes.signals").u8string());view.lights_=view.simulation_.trafficLights();view.policyRegions_=defaultSignalRegions(view.lights_);view.automatic_=false;view.workspace_=6;
        view.policyRuntime_.load(python,std::string(TRAFFIC_PROJECT_ROOT)+"/scripts/rl_policy_worker.py",weights,"Auto");
        const auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(30);
        while(!view.policyRuntime_.loaded() || view.policyRuntime_.busy()){render(view);if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Camera policy load timed out: "+view.policyStatus_);std::this_thread::sleep_for(std::chrono::milliseconds(5));}
        require(view.policyRuntime_.contract().cameras.size()==8,"Camera model lost its individual camera bindings");
        const auto original=view.policyRegions_[0].group;view.policyRegions_[0].group=(original+1)%4;bool rejected=false;
        try{view.enableLoadedPolicy();}catch(const std::exception&){rejected=true;}require(rejected && !view.holdTiming_.active(),"Mismatched camera binding was accepted");view.policyRegions_[0].group=original;
        view.enableLoadedPolicy();for(int i=0;i<60;++i)advancePolicy(view,.1);render(view);
        while(view.policyRuntime_.busy()){render(view);if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Camera policy inference timed out");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
        require(view.policyHoldEnabled_,"Camera model could not control the simulation");
        auto state=view.trainingSnapshot();const auto& contract=view.policyRuntime_.contract();auto values=cameraClassificationFeatures(state,contract.cameras,contract.cameraTiming,contract.greenHistory);require(values.size()==(contract.greenHistory?36:contract.cameraTiming?32:24) && state.lights.size()==8,"Camera inference width differs from recording");
        // Observations are intentionally collapsed in the normal sidebar. Open
        // that section explicitly, as the group-observation smoke test does.
        ImGui::NewFrame();ImGui::Begin("Camera policy observations test");
        ImGui::GetStateStorage()->SetInt(ImGui::GetID("Live policy observations"),1);
        ImGui::LogToBuffer();view.policyPanel();const std::string text=GImGui->LogBuffer.c_str();ImGui::LogFinish();ImGui::End();ImGui::Render();
        require(text.find("Individual camera classifications")!=std::string::npos,"RL section does not display individual camera classes");
        if(contract.cameraTiming)require(text.find("queue ages")!=std::string::npos,"RL section omits the timed camera inputs");
        require(text.find("Loaded policy groups: 4")!=std::string::npos && text.find("Model actions: 4 group requests + Hold = 5")!=std::string::npos,"Panel reports the wrong model group/action count");
        require(text.find("= "+std::to_string(values.size())+" values")!=std::string::npos,"Camera model input summary ignores camera/history features");
        view.stopPolicy();view.policyRuntime_.shutdown();
    }
    static void policySelection(SimulationView& view,const char* python,const char* weights){
        view.workspace_=6;view.running_=false;view.policyRuntime_.load(python,std::string(TRAFFIC_PROJECT_ROOT)+"/scripts/rl_policy_worker.py",weights,"Auto");
        auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(15);bool opened=false;
        while(!opened){render(view);auto* popup=ImGui::FindWindowByName("Choose policy model");opened=popup && popup->Active;if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Unknown-model UI did not request model selection");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
        require(!view.policyRuntime_.loaded() && view.policyFamily_==0,"Unknown weights silently guessed a policy family");view.policyRuntime_.shutdown();
    }
    static void policy(SimulationView& view,const char* python,const char* weights,bool masked=false){
        loadEditorFixture(view);view.automatic_=false;view.workspace_=6;
        TrafficLight west;west.id=1;west.a={180,235};west.b={180,265};west.outDirection={1,0};
        auto east=west;east.id=2;east.a.x=east.b.x=320;east.outDirection={-1,0};
        auto north=west;north.id=3;north.a={235,180};north.b={265,180};north.outDirection={0,1};
        auto south=north;south.id=4;south.a.y=south.b.y=320;south.outDirection={0,-1};
        view.lights_={west,east,north,south};view.simulation_.setTrafficLights(view.lights_);view.laneExitsReady_=true;render(view);
        view.policyRuntime_.load(python,std::string(TRAFFIC_PROJECT_ROOT)+"/scripts/rl_policy_worker.py",weights,"Auto");
        auto deadline=std::chrono::steady_clock::now()+std::chrono::seconds(15);
        while(!view.policyRuntime_.loaded()){render(view);if(!view.policyRuntime_.loaded() && !view.policyRuntime_.busy())throw std::runtime_error(view.policyStatus_);if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("UI policy load timed out");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
        require(view.policyRegions_.size()==4 && view.policyObservation_.mask==std::array<double,2>{1,1},"RL UI did not group the four lights into two agents");
        if(view.policyRuntime_.trainingSchema()){
            require(view.policyAlgorithm_=="DuelingDQN","UI did not identify the train.ipynb implementation");
            if(masked)view.trainingTr_=20;
            view.holdTiming_.begin(view.lights_,view.policyRegions_,0,view.trainingMaxRed_,view.trainingTr_,view.trainingYellow_,view.trainingMinGreen_);
            view.policyHoldEnabled_=true;view.simulation_.setTrafficLights(view.lights_);++view.policyEpoch_;view.policyNextDecision_=0;view.updateTraining();
            if(!masked)for(int tick=0;tick<170;++tick)advancePolicy(view,.1);
            render(view);
            while(view.policyRuntime_.busy()){render(view);if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Dueling policy inference timed out");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
            require(view.trainingAction_==(masked?-1:1) && view.holdTiming_.active(),"Dueling policy request did not reach the hold controller");
            if(masked){
                for(int tick=0;tick<290;++tick){advancePolicy(view,.1);auto t=view.simulation_.seconds();const auto& lights=view.simulation_.trafficLights();
                    if(t<23-1e-6)require(lights[0].phase(t)!=LightPhase::Green && lights[2].phase(t)!=LightPhase::Green,"Masked policy shortened startup yellow/20-second Tr");}
                view.policyNextDecision_=view.simulation_.seconds();render(view);
                while(view.policyRuntime_.busy()){render(view);if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("Masked policy inference timed out");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
                require(view.trainingAction_==1,"Masked policy did not permit a switch after minimum green");
                // The accepted request now starts Tg at its actual decision boundary,
                // before this test finishes polling/rendering. Measure from that start.
                const int current=view.holdTiming_.greenGroup();require(current>=0,"Masked policy skipped green countdown");
                const double tgRemaining=view.trainingSnapshot().groups[current].tgCountdown;require(tgRemaining>0,"Masked policy skipped Tg");
                const double switched=view.simulation_.seconds()-(view.trainingTg_-tgRemaining);bool released=false;
                for(int tick=0;tick<300;++tick){advancePolicy(view,.1);auto t=view.simulation_.seconds();const auto& lights=view.simulation_.trafficLights();
                    if(lights[2].phase(t)==LightPhase::Green){require(t+1e-6>=switched+28,"Masked policy shortened Tg/yellow/20-second Tr");released=true;}}
                require(released,"Masked policy never released the requested green");
            }
            for(int tick=0;tick<200;++tick){advancePolicy(view,.1);double t=view.simulation_.seconds();const auto& lights=view.simulation_.trafficLights();
                require(lights[0].phase(t)==lights[1].phase(t) && lights[2].phase(t)==lights[3].phase(t),"Dueling policy desynchronized paired signals");
                require(!(lights[0].phase(t)==LightPhase::Green && lights[2].phase(t)==LightPhase::Green),"Dueling policy allowed conflicting greens");}
            view.stopPolicy();require(!view.holdTiming_.active() && view.lights_[0].greenSeconds==west.greenSeconds,"Dueling policy stop did not restore manual timing");
            view.policyRuntime_.shutdown();return;
        }
        view.policyTiming_.begin(view.lights_,view.policyRegions_,0);view.simulation_.setTrafficLights(view.lights_);++view.policyEpoch_;view.policyNextDecision_=0;
        render(view);
        while(view.policyRuntime_.busy()){render(view);if(std::chrono::steady_clock::now()>deadline)throw std::runtime_error("UI policy inference timed out");std::this_thread::sleep_for(std::chrono::milliseconds(5));}
        require(view.policyTiming_.active() && view.policyTiming_.pending()==std::array<double,2>{5,5},"Policy actions did not reach the UI timing controller");
        for(int tick=0;tick<200;++tick){advancePolicy(view,.1);double t=view.simulation_.seconds();auto& lights=view.simulation_.trafficLights();
            require(lights[0].phase(t)==lights[1].phase(t) && lights[2].phase(t)==lights[3].phase(t),"Paired UI lights drifted out of sync");
            require(!(lights[0].phase(t)==LightPhase::Green && lights[2].phase(t)==LightPhase::Green),"UI policy allowed conflicting green groups");}
        view.stopPolicy();require(!view.policyTiming_.active() && view.lights_[0].greenSeconds==west.greenSeconds,"UI stop did not restore manual timing");
        view.policyTiming_.begin(view.lights_,view.policyRegions_,view.simulation_.seconds());view.simulation_.setTrafficLights(view.lights_);
        view.reset();require(!view.policyTiming_.active() && view.lights_[0].greenSeconds==west.greenSeconds,"Simulation reset kept policy timing active");
        view.policyRuntime_.shutdown();
    }
    static void loadEditorFixture(SimulationView& view){
        // Example files are editable by users; keep UI assertions independent
        // of saved changes to the application's seven-lane demonstration.
        NodeGraph graph;graph.explicitDestinations=true;
        for(Vec2 point:std::vector<Vec2>{{20,250},{250,250},{250,20},{480,250},{250,480}})graph.addNode(point);
        for(int node:{0,2,3,4})graph.nodes[node].destination=true;
        graph.nodes[0].spawn=true;
        for(auto ends:std::vector<std::pair<int,int>>{{0,1},{2,1},{1,3},{1,4}})graph.connect(ends.first,ends.second,3.5,8);
        for(int road=0;road<4;++road){graph.connections[road].roadType=road==1 || road==3?2:1;graph.connections[road].laneCount=road==1?3:road==3?2:7;}
        graph.connections[3].reverseLaneCount=4;
        graph.setLaneTurnRule(0,{0,0,{{2,{0}}}});
        for(int lane=1;lane<6;++lane)graph.setLaneTurnRule(0,{0,lane,{{3,{0,1,2,3,4,5,6}}}});
        graph.setLaneTurnRule(0,{0,6,{{4,{1}}}});
        view.cancelEditorAction();view.graph_=std::move(graph);view.source_=Map(500,500,std::vector<Tile>(250000,Tile::Road));view.lights_.clear();
        view.running_=false;view.workspace_=1;view.selectedNode_=1;view.turnRoad_=0;view.turnDirection_=0;view.turnLane_=1;view.reset();
    }
    static void startup(SimulationView& view){
        require(view.engineReady_,"Engine failed to initialize");
        if(!view.running_){
            render(view,.1);require(!view.isAdvancing() && view.elapsed_==0,"Paused startup advanced traffic");
            view.running_=true;
        }
        for(int frame=0;frame<50;++frame){render(view,.1);require(view.isAdvancing(),"Simulation paused during startup");}
        require(view.elapsed_>.5,"Simulation clock did not advance");
        require(view.spawned_>0,"Selected engine did not spawn vehicles");
        require((view.sumo_!=nullptr)==(view.engine_==SimulationEngine::Sumo),"Engine selection did not attach the right controller");
        auto time=view.simulation_.seconds();auto visibleVertices=ImGui::GetDrawData()->TotalVtxCount;view.simulationDisplay_=false;
        for(int frame=0;frame<5;++frame)render(view,.1);
        require(view.simulation_.seconds()>time && view.running_,"Hiding the simulation display paused or reset the simulation");
        require(ImGui::GetDrawData()->TotalVtxCount<visibleVertices,"Hidden display still rendered the simulation canvas");
        time=view.simulation_.seconds();view.simulationDisplay_=true;render(view,.1);require(view.simulation_.seconds()>time,"Restoring display stopped physics");
    }
    static void destinationRemoval(SimulationView& view){
        NodeGraph graph;graph.explicitDestinations=true;
        for(Vec2 point:{Vec2{15,40},Vec2{100,40},Vec2{185,40}})graph.addNode(point);
        graph.nodes[0].spawn=true;graph.nodes[2].destination=true;
        graph.connect(0,1,5,8);graph.connect(1,2,5,8);for(auto& road:graph.connections)road.roadType=1;
        view.source_=Map(200,80,std::vector<Tile>(16000,Tile::Road));view.graph_=graph;view.lights_.clear();view.running_=false;view.reset();
        view.workspace_=1;view.selectedNode_=1;view.nodePopupTab_=0;
        auto panel=[&](const char* activate=nullptr){
            ImGui::NewFrame();ImGui::Begin("Destination removal UI test");ImGui::OpenPopup("Node settings");
            if(activate){
                ImGuiWindow* content=nullptr;for(auto* window:GImGui->Windows)if(window->WasActive && std::string(window->Name).find("/Node content_")!=std::string::npos)content=window;
                require(content!=nullptr,"Node settings content is missing");
                GImGui->NavActivateId=GImGui->NavActivateDownId=content->GetID(activate);GImGui->NavInputSource=ImGuiInputSource_Keyboard;
            }
            ImGui::LogToBuffer();view.nodePopup();const std::string text=GImGui->LogBuffer.c_str();ImGui::LogFinish();ImGui::End();ImGui::Render();return text;
        };
        panel();auto text=panel();require(text.find("Remove all arriving vehicles")!=std::string::npos,"Per-node removal checkbox is missing");
        panel("Remove all arriving vehicles");
        require(view.graph_.nodes[1].removeArrivingVehicles && view.graph_.nodes[1].destination,"Enabling removal did not mark the node as a destination");
        require(!view.graph_.nodes[2].removeArrivingVehicles && view.laneExitsReady_ && !view.running_,"Checkbox affected another node or still requires exits");
        require(view.graph_.connections.size()==2 && view.graph_.connections[0].laneTurns.empty(),"Checkbox modified the authored roads or invented manual exits");
        const auto file=std::filesystem::temp_directory_path()/("traffic-arrival-removal-"+newSimulationRunId()+".traffic");
        view.configurationIncludeWeights_=false;view.saveConfiguration(file.u8string());view.loadConfiguration(file.u8string());
        require(view.graph_.nodes[1].removeArrivingVehicles && view.graph_.nodes[1].destination && !view.running_,"Configuration round trip lost the node checkbox");
        std::filesystem::remove(file);view.selectedNode_=1;view.nodePopupTab_=0;panel();panel();
        panel("Remove all arriving vehicles");require(!view.graph_.nodes[1].removeArrivingVehicles && view.graph_.nodes[1].destination,"Disabling removal unexpectedly cleared the destination");
        panel();panel("Remove all arriving vehicles");panel();panel("Trip destination");
        require(!view.graph_.nodes[1].destination && !view.graph_.nodes[1].removeArrivingVehicles,"Clearing the destination left arrival removal enabled");
    }
    static void nativeWorkspace(){
        SimulationView view;
        require(view.engine_==SimulationEngine::Native && view.engineReady_ && !view.sumo_ && !view.running_,"Default desktop must start paused on Native without a SUMO runtime");
        for(int page:{0,1,2,3,4,5,6,7,8,9,10}){
            view.workspace_=page;ImGui::NewFrame();ImGui::LogToBuffer();view.frame(0);
            const std::string text=GImGui->LogBuffer.c_str();ImGui::LogFinish();ImGui::Render();
            for(const char* name:{"Design","Simulate","Train","Evaluate","Project"})require(text.find(name)!=std::string::npos,"A workflow is missing from navigation");
            require(view.engine_==SimulationEngine::Native && !view.sumo_ && !view.running_,"Browsing workflows activated a legacy engine or advanced traffic");
            if(page==7)require(text.find("Add traffic lights ->")!=std::string::npos,"Training setup has no direct link for missing lights");
            if(page==8)require(text.find("Run first comparison")!=std::string::npos && text.find("Current simulation snapshot")!=std::string::npos,"Results empty state or snapshot cards are missing");
        }
        view.workspace_=0;render(view);ImGuiWindow* settings=nullptr;
        for(auto* window:GImGui->Windows)if(window->Active && std::string(window->Name).find("/Controls_")!=std::string::npos)settings=window;
        require(settings!=nullptr,"Settings panel is missing");
        auto& io=ImGui::GetIO();const ImVec2 divider{settings->Pos.x+settings->Size.x+5,settings->Pos.y+50};
        io.AddMousePosEvent(divider.x,divider.y);render(view);
        io.AddMouseButtonEvent(0,true);render(view);
        require(std::abs(view.sidebarWidth_-440)<.1,"Starting a resize jumped the settings width");
        io.AddMousePosEvent(divider.x+90,divider.y);render(view);io.AddMouseButtonEvent(0,false);render(view);
        require(view.sidebarResized_ && std::abs(view.sidebarWidth_-530)<.1,"Dragging the divider did not resize settings");
        // Follow the missing-light checklist action using an actual pointer click.
        auto checklist=[&](){ImGui::NewFrame();ImGui::SetNextWindowPos({20,20});ImGui::SetNextWindowSize({500,400});ImGui::Begin("Checklist action test");view.setupChecklist();auto rect=GImGui->LastItemData.Rect;ImGui::End();ImGui::Render();return rect.GetCenter();};
        view.workspace_=7;auto point=checklist();
        io.AddMousePosEvent(point.x,point.y);checklist();
        io.AddMouseButtonEvent(0,true);checklist();
        io.AddMouseButtonEvent(0,false);checklist();
        require(view.workspace_==2 && view.setupFocus_==1,"Missing-light action did not open light placement");
    }
    static void switching(SimulationView& view){
        auto tiles=view.source_.tiles;auto nodes=view.graph_.nodes.size(),roads=view.graph_.connections.size();auto speed=view.profiles_[2].motion.speedMean;
        startup(view);
        view.selectEngine(SimulationEngine::Native);
        require(view.engineReady_ && !view.sumo_ && !view.running_,"Native activation failed or did not pause");
        require(view.simulation_.entities().empty() && view.elapsed_==0,"Engine switch did not reset traffic");
        view.workspace_=5;render(view);require(view.engine_==SimulationEngine::Native,"Browsing a section changed engines");
        view.running_=true;startup(view);
        view.selectEngine(SimulationEngine::Sumo);
        require(view.engineReady_ && view.sumo_ && !view.running_,"SUMO reactivation failed or did not pause");
        require(view.simulation_.entities().empty() && view.elapsed_==0,"SUMO reactivation did not reset traffic");
        require(view.source_.tiles==tiles && view.graph_.nodes.size()==nodes && view.graph_.connections.size()==roads && view.profiles_[2].motion.speedMean==speed,"Engine switch changed the design or profiles");
    }
    static ImVec2 cancelButton(){
        for(auto* window:ImGui::GetCurrentContext()->Windows)if(window->Active && std::string(window->Name).find("Active tool")!=std::string::npos)
            return {window->Pos.x+35,window->Pos.y+19};
        throw std::runtime_error("Active editor action has no visible Cancel button");
    }
    static void tools(SimulationView& view){
        view.running_=false;view.workspace_=1;view.mapZoom_=2;
        for(int tool=0;tool<10;++tool){
            view.cancelEditorAction();
            switch(tool){
                case 0:view.connectionFrom_=1;break;
                case 1:view.connectionFrom_=1;view.severing_=true;break;
                case 2:view.drawingRoad_=true;view.roadDraft_={{20,65},{30,65}};view.roadDraftWidths_={3.5,4};break;
                case 3:view.splittingRoad_=true;break;
                case 4:view.editorMode_=3;break;
                case 5:view.editorMode_=1;break;
                case 6:view.editorMode_=7;view.linkedStage_=1;view.linePending_=true;break;
                case 7:view.editorMode_=8;view.linePending_=true;break;
                case 8:view.placeLight_=true;break;
                case 9:view.placingRoadSignal_=true;break;
            }
            auto tiles=view.source_.tiles;auto nodes=view.graph_.nodes.size(),roads=view.graph_.connections.size();
            render(view);require(view.editorActionActive(),"Tool did not stay active until cancelled");
            auto point=cancelButton();auto& io=ImGui::GetIO();io.AddMousePosEvent(point.x,point.y);render(view);
            io.AddMouseButtonEvent(0,true);render(view);io.AddMouseButtonEvent(0,false);render(view);
            require(!view.editorActionActive(),"Cancel button did not cancel the editor action");
            require(view.connectionFrom_==-1 && !view.severing_ && view.roadDraft_.empty() && view.roadDraftWidths_.empty(),"Cancel left a stale connection or sketch");
            require(view.source_.tiles==tiles && view.graph_.nodes.size()==nodes && view.graph_.connections.size()==roads,"Cancel click changed the map underneath it");
        }
        view.connectionFrom_=1;render(view);auto& io=ImGui::GetIO();
        io.AddKeyEvent(ImGuiKey_Escape,true);render(view);io.AddKeyEvent(ImGuiKey_Escape,false);render(view);
        require(!view.editorActionActive(),"Escape did not cancel a connection");
        view.manualOpen_=true;render(view);require(ImGui::FindWindowByName("User manual")->Active,"In-app manual did not open");
        std::snprintf(view.manualSearch_,sizeof(view.manualSearch_),"cancel");render(view);
        view.manualSearch_[0]=0;view.manualChapter_=1;render(view);
        io.AddKeyEvent(ImGuiKey_Escape,true);render(view);io.AddKeyEvent(ImGuiKey_Escape,false);render(view);
        require(!view.manualOpen_,"Escape did not close the manual");
        loadEditorFixture(view);
        // Render every panel in a constrained window; detect unbalanced popup,
        // child and tab scopes, including after a signal is added at this node.
        for(int panel=0;panel<5;++panel){
            view.nodePopupTab_=panel;
            for(int frame=0;frame<3 && view.nodePopupTab_>=0;++frame){ImGui::NewFrame();ImGui::Begin("Node editor test");ImGui::OpenPopup("Node settings");view.nodePopup();ImGui::End();ImGui::Render();}
            require(view.nodePopupTab_==-1,"Requested node panel did not open");
        }
        auto signal=roadSignalAtNode(view.graph_,0,1);view.addLight(signal.a,signal.b,false,{},{},signal.outDirection,1);
        view.nodePopupTab_=3;ImGui::NewFrame();ImGui::Begin("Node editor test");ImGui::OpenPopup("Node settings");view.nodePopup();ImGui::End();ImGui::Render();
        view.workspace_=2;render(view);
        // Edit a single source lane in the sidebar while the map remains available.
        loadEditorFixture(view);view.laneExitEditorOpen_=true;render(view);
        require(view.turnDraftLane_==1 && !view.turnExits_.empty(),"Lane editor did not load the selected source lane");
        auto original=view.graph_.laneTurnRule(0,0,0)->exits.size();
        view.toggleLaneExit(2,0,3);
        require(view.turnDirty_ && view.graph_.laneTurnRule(0,0,0)->exits.size()==original,"Map picking committed an unfinished draft");
        view.toggleLaneExit(2,0,3); // Clicking again removes this exact target.
        view.toggleLaneExit(2,0,4);
        view.toggleLaneExit(3,1,4); // Reverse carriageway has its own lane count.
        for(auto& draft:view.turnExits_)if(draft.road==2 && draft.direction==0)draft.priorities[4]=7;
        require(view.applyLaneExitDraft(),"Visual lane choices could not be applied");
        require(view.graph_.turnAllowed(0,0,0,2,0,3) && !view.graph_.turnAllowed(0,0,0,2,0,2),"Numbered picking selected the wrong target lane");
        require(view.graph_.turnAllowed(0,0,0,3,1,3),"Reverse-direction target was lost");
        require(view.graph_.turnAllowed(0,0,1,2,0,2),"Editing lane 1 changed lane 2's connections");
        auto rule=view.graph_.laneTurnRule(0,0,0);bool prioritySaved=false;
        for(const auto& exit:rule->exits)if(exit.road==2)prioritySaved=exit.priorities==std::vector<int>{7};
        require(prioritySaved,"Visual picking lost the movement priority");
        render(view);view.turnLane_=2;render(view);
        require(view.turnDraftLane_==2 && view.turnExits_.size()==1 && view.turnExits_[0].road==2,"Switching source lane leaked the previous lane's preview");
        view.toggleLaneExit(3,0,1);view.turnDraftNode_=-1;render(view);
        require(!view.turnDirty_ && view.turnExits_.size()==1,"Reload did not discard the unsaved target");
        auto& editorIo=ImGui::GetIO();editorIo.AddKeyEvent(ImGuiKey_Escape,true);render(view);editorIo.AddKeyEvent(ImGuiKey_Escape,false);render(view);
        require(!view.laneExitEditorOpen_,"Escape left the map in lane-picking mode");
        view.graph_.connections[0].laneTurns.clear();view.running_=true;
        require(view.validateRun() && view.running_ && !view.validationIssues_.empty() && !view.validationBlocking_,"Optional missing connections still block simulation");
        auto time=view.simulation_.seconds();render(view,.1);
        require(ImGui::FindWindowByName("Lane connection warning")->Active && view.simulation_.seconds()>time,"Missing-connection warning did not open or stopped ticking");
        require(!view.validationNotice_,"Run warning was not consumed");
        view.advanceTick(.1);require(!view.validationNotice_,"Missing connections warned again during an ordinary tick");
        require(view.validateRun() && view.validationNotice_,"A later run with missing connections did not warn again");
        view.graph_.connections[0].laneTurns.push_back({0,99,{}});
        require(!view.validateRun() && !view.running_ && view.validationBlocking_,"Malformed lane connections were treated as merely missing");
    }
};
}
int main(int argc,char** argv){
    ImGui::CreateContext();
    try {
        auto& io=ImGui::GetIO();io.DisplaySize={1280,900};io.DeltaTime=.1f;io.IniFilename=nullptr;
        unsigned char* pixels;int width,height;io.Fonts->GetTexDataAsRGBA32(&pixels,&width,&height);
        std::string mode=argc>1?argv[1]:"sumo";
        {
            traffic::SimulationView view(nullptr,mode=="destination-nodes" || mode=="audit-policy-setup" || mode=="policy-latency" || mode=="group-observations" || mode=="configuration" || mode=="native" || mode=="testing" || mode=="lane-timers" || mode=="normal-tr" || mode=="tools" || mode=="policy" || mode=="policy-masked" || mode=="policy-select" || mode=="policy-practical" || mode=="policy-cleanup" || mode=="policy-notebook" || mode=="policy-notebook-native" || mode=="policy-cameras" || mode=="training" || mode=="training-episodes" || mode=="results" || mode=="green-clear" || mode=="delete-vehicle"?traffic::SimulationEngine::Native:traffic::SimulationEngine::Sumo);
            if(mode=="audit-policy-setup"){require(argc==10,"Expected configuration, Python, weights, output, duration, controller (model/fixed), seed and vehicle cap");const std::string controller=argv[7];require(controller=="model" || controller=="fixed","Expected controller model or fixed");traffic::SimulationViewTestAccess::auditSavedPolicy(view,argv[2],argv[3],argv[4],argv[5],std::stod(argv[6]),controller=="fixed",std::stoi(argv[8]),std::stoi(argv[9]));}
            else if(mode=="policy-latency" || mode=="policy-latency-sumo"){require(argc==6,"Expected Python, worker, weights and report path");traffic::SimulationViewTestAccess::policyLatency(view,argv[2],argv[3],argv[4],argv[5]);}
            else if(mode=="group-observations")traffic::SimulationViewTestAccess::groupObservations(view);
            else if(mode=="configuration" || mode=="configuration-sumo")traffic::SimulationViewTestAccess::configuration(view);
            else if(mode=="testing" || mode=="testing-sumo")traffic::SimulationViewTestAccess::testing(view);
            else if(mode=="policy"){require(argc==4,"Policy UI test requires Python and ONNX paths");traffic::SimulationViewTestAccess::policy(view,argv[2],argv[3]);}
            else if(mode=="policy-masked"){require(argc==4,"Masked policy UI test requires Python and weights paths");traffic::SimulationViewTestAccess::policy(view,argv[2],argv[3],true);}
            else if(mode=="normal-tr")traffic::SimulationViewTestAccess::normalTr(view);
            else if(mode=="lane-timers")traffic::SimulationViewTestAccess::laneTimers(view);
            else if(mode=="policy-select"){require(argc==4,"Policy selection test requires Python and ONNX paths");traffic::SimulationViewTestAccess::policySelection(view,argv[2],argv[3]);}
            else if(mode=="training-episodes" || mode=="training-episodes-sumo"){require(argc==2 || argc==3,"Expected optional episode dataset folder");traffic::SimulationViewTestAccess::trainingEpisodes(view,argc==3?argv[2]:nullptr);}
            else if(mode=="policy-cameras" || mode=="policy-cameras-sumo"){require(argc==4,"Expected Python and camera weights");traffic::SimulationViewTestAccess::cameraPolicy(view,argv[2],argv[3]);}
            else if(mode=="policy-notebook" || mode=="policy-notebook-native"){require(argc==4,"Expected Python and notebook weights");traffic::SimulationViewTestAccess::practicalPolicy(view,argv[2],argv[3],true,false,mode=="policy-notebook");}
            else if(mode=="policy-practical"){require(argc==4,"Expected Python and practical weights");traffic::SimulationViewTestAccess::practicalPolicy(view,argv[2],argv[3]);}
            else if(mode=="policy-cleanup"){require(argc==4,"Expected Python and practical weights");traffic::SimulationViewTestAccess::practicalPolicy(view,argv[2],argv[3],false,true);}
            else if(mode=="training")traffic::SimulationViewTestAccess::training(view);
            else if(mode=="results")traffic::SimulationViewTestAccess::results(view);
            else if(mode=="green-clear")traffic::SimulationViewTestAccess::greenCompletion(view);
            else if(mode=="delete-vehicle")traffic::SimulationViewTestAccess::deleteVehicle(view);
            else if(mode=="tools")traffic::SimulationViewTestAccess::tools(view);
            else if(mode=="destination-nodes")traffic::SimulationViewTestAccess::destinationRemoval(view);
            else if(mode=="switch")traffic::SimulationViewTestAccess::switching(view);
            else if(mode=="native"){traffic::SimulationViewTestAccess::nativeWorkspace();traffic::SimulationViewTestAccess::startup(view);}
            else traffic::SimulationViewTestAccess::startup(view);
        }
        ImGui::DestroyContext();std::cout<<mode<<" UI checks passed\n";return 0;
    }catch(const std::exception& e){ImGui::DestroyContext();std::cerr<<e.what()<<"\n";return 1;}
}
