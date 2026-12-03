#include "traffic/SimulationView.hpp"
#include "imgui.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <exception>

namespace traffic {
SimulationView::~SimulationView(){try{stopTesting("App closed");stopTraining("app_closed");}catch(...) {}}
TrainingSnapshot SimulationView::trainingSnapshot() const {
    auto result=waitTracker_.snapshot();const bool practical=policyHoldEnabled_?policyRuntime_.practicalSchema():trainingPractical_;holdTiming_.annotate(result,practical,policyHoldEnabled_?policyRuntime_.classificationSchema():trainingPractical_);
    if(policyHoldEnabled_ && policyRuntime_.legacyGroupSchema())for(std::size_t g=0;g<result.groups.size();++g)if(result.groups[g].phase!=0 || result.groups[g].category<=0)result.actionMask[g]=0;
    return result;
}
void SimulationView::updateTraining(){
    waitTracker_.update(lights_,simulation_.entities(),policyRegions_,simulation_.seconds(),queueConfig_);
    trainingRecorder_.waits(waitTracker_.takeCompleted());
    if(trainingRecorder_.active() && simulation_.seconds()+1e-9>=trainingNextSample_){trainingRecorder_.sample(trainingSnapshot());trainingNextSample_=simulation_.seconds()+1;}
}
void SimulationView::stopTraining(const std::string& outcome){
    policyHoldEnabled_=false;
    std::exception_ptr failure;
    try {
    if(outcome=="start_failed"){trainingRecorder_.close();trainingDataset_.cancel();}
    else if(trainingRecorder_.active()){
        auto final=trainingSnapshot();trainingRecorder_.transition(trainingPrevious_,trainingAction_,final,true,trainingForced_);
        waitTracker_.finish(simulation_.seconds(),outcome);trainingRecorder_.waits(waitTracker_.takeCompleted());trainingRecorder_.close();trainingStatus_="Saved training run: "+trainingRecorder_.directory();
    }
    if(trainingDataset_.active()){auto root=trainingDataset_.root();trainingDataset_.finish();trainingStatus_="Appended training run to "+root+"/transitions.jsonl";}
    }catch(...){failure=std::current_exception();trainingStatus_="Dataset append failed; the per-run recording is preserved. Close programs holding the CSV/JSON files and retry saving.";}
    if(holdTiming_.active()){holdTiming_.stop(lights_);simulation_.setTrafficLights(lights_);}
    if(randomDemand_.active()){for(auto& source:randomDemand_.sources())if(source.node>=0 && source.node<static_cast<int>(graph_.nodes.size()))graph_.nodes[source.node].rate=source.originalRate;randomDemand_.stop();}
    if(failure)std::rethrow_exception(failure);
}
void SimulationView::startTraining(){
    if(trainingDataset_.active())throw std::runtime_error("Finish saving the previous dataset append before starting another run");
    if(!validateRun())throw std::runtime_error("Assign all lane exits before collecting training data");
    auto savedRegions=policyRegions_;stopPolicy();policyRuntime_.shutdown();policyAlgorithm_.clear();seed_=static_cast<int>(demandConfig_.seed);reset();
    policyRegions_=defaultSignalRegions(lights_);for(auto& region:policyRegions_){auto saved=std::find_if(savedRegions.begin(),savedRegions.end(),[&](auto& r){return r.lightId==region.lightId;});auto light=std::find_if(lights_.begin(),lights_.end(),[&](const auto& l){return l.id==region.lightId;});if(saved!=savedRegions.end() && light->trJunction<0)region=*saved;}
    std::vector<DemandSource> sources;for(std::size_t node=0;node<graph_.nodes.size();++node)if(graph_.nodes[node].spawn)sources.push_back({static_cast<int>(node),graph_.nodes[node].rate});if(sources.empty())throw std::runtime_error("Mark at least one spawn node");
    auto root=std::filesystem::u8path(trainingDirectory_);if(root.is_relative())root=std::filesystem::path(TRAFFIC_PROJECT_ROOT)/root;
    // Validate controller settings before creating files; store original signals
    // in the snapshot so the same experiment can be restarted from its seed.
    auto check=lights_;HoldSignalController validate;validate.begin(check,policyRegions_,0,trainingMaxRedSeconds(),trainingTr_,trainingYellow_,trainingMinGreen_,trainingTg_);
    SignalWaitTracker validateQueue;validateQueue.update(lights_,{},policyRegions_,0,queueConfig_);if(trainingRandomSpawns_){RandomDemand validateDemand;validateDemand.begin(sources,demandConfig_);}
    configureTrainingCameras(lights_,policyRegions_,queueConfig_,trainingPractical_);simulation_.setTrafficLights(lights_);
    auto directory=std::filesystem::u8path(trainingDataset_.begin(root.u8string(),trainingAppend_,demandConfig_.seed));
    try{
        trainingRecorder_.open(directory.u8string(),demandConfig_.seed,queueConfig_,demandConfig_,trainingMaxRedSeconds(),trainingTr_,trainingYellow_,0,signalGroupCount(policyRegions_),{trainingPractical_,trainingTg_,trainingMinGreen_,trainingDecisionInterval_,trainingSwitchPenalty_});
        source_.savePng((directory/"map.png").u8string());graph_.save((directory/"network.nodes").u8string());simulation_.saveTrafficLights((directory/"map.png.signals").u8string());simulation_.saveTrafficLights((directory/"network.nodes.signals").u8string());
        std::ofstream layout(directory/"camera_groups.csv");layout<<std::setprecision(17)<<"signal_id,group,camera_range_m,camera_width_m\n";for(auto& region:policyRegions_)layout<<region.lightId<<','<<region.group<<','<<queueConfig_.horizon<<','<<(region.width>0?region.width:length(std::find_if(lights_.begin(),lights_.end(),[&](auto& light){return light.id==region.lightId;})->b-std::find_if(lights_.begin(),lights_.end(),[&](auto& light){return light.id==region.lightId;})->a))<<'\n';
        std::ofstream environment(directory/"environment.json");environment<<std::setprecision(17)<<"{\"meters_per_pixel\":"<<source_.metersPerPixel<<",\"decision_interval\":"<<trainingDecisionInterval_<<",\"min_green\":"<<trainingMinGreen_<<",\"vehicle_limit\":"<<maximumVehicles_<<",\"random_spawns\":"<<(trainingRandomSpawns_?"true":"false")<<",\"random_actions\":"<<(trainingRandomActions_?"true":"false")<<",\"engine\":\""<<(engine_==SimulationEngine::Native?"Native":"SUMO")<<"\"}\n";
        std::ofstream profiles(directory/"vehicle_profiles.csv");profiles<<std::setprecision(17)<<"kind,length_mean,length_sd,width_mean,width_sd,speed_mean,speed_sd,accel_mean,accel_sd,min_gap,headway,deceleration,emergency_deceleration,lateral_gap,spawn_percent\n";auto mix=simulation_.spawnPercentages();for(int kind=0;kind<vehicleKindCount;++kind){const auto& p=profiles_[kind];profiles<<kind<<','<<p.length.mean<<','<<p.length.stdDev<<','<<p.width.mean<<','<<p.width.stdDev<<','<<p.motion.speedMean<<','<<p.motion.speedStdDev<<','<<p.motion.accelerationMean<<','<<p.motion.accelerationStdDev<<','<<p.minGap<<','<<p.tau<<','<<p.deceleration<<','<<p.emergencyDeceleration<<','<<p.lateralMinGap<<','<<mix[kind]<<'\n';}
        holdTiming_.begin(lights_,policyRegions_,0,trainingMaxRedSeconds(),trainingTr_,trainingYellow_,trainingMinGreen_,trainingTg_);simulation_.setTrafficLights(lights_);
        if(trainingRandomSpawns_){randomDemand_.begin(sources,demandConfig_,0);trainingRecorder_.demand(randomDemand_.takeEvents());}
        trainingRandom_.seed(demandConfig_.seed^0xa6c124u);trainingAction_=-1;trainingNextDecision_=0;trainingNextSample_=1;trainingForced_=false;waitTracker_.reset();updateTraining();trainingPrevious_=trainingSnapshot();trainingRecorder_.sample(trainingPrevious_);running_=true;trainingStatus_="Recording to "+directory.u8string();
    }catch(...){stopTraining("start_failed");throw;}
}
void SimulationView::trainingPanel(){
    ImGui::SeparatorText("Training data");
    ImGui::TextWrapped("Design a map, assign its lane exits and lights, then collect observations and transitions for up to 64 groups. Start resets traffic to the chosen seed.");
    greenCountdownControl();
    bool recording=trainingRecorder_.active();
    ImGui::BeginDisabled(recording);
    ImGui::TextUnformatted("Output folder");ImGui::SetNextItemWidth(-1);ImGui::InputText("##training_directory",trainingDirectory_,sizeof(trainingDirectory_));ImGui::EndDisabled();
    ImGui::BeginDisabled(recording || trainingDataset_.active());ImGui::Checkbox("Append to existing dataset",&trainingAppend_);ImGui::EndDisabled();
    ImGui::TextWrapped("Finished runs are added to this folder's combined transitions.jsonl. Each run keeps its own CSVs and scenario snapshot. New dataset mode requires an empty folder.");
    bool assigned=!policyRegions_.empty() && policyRegions_.size()==lights_.size();for(const auto& region:policyRegions_)assigned=assigned && region.group>=0 && region.group<maximumSignalGroups;
    bool ready=engineReady_ && !lights_.empty() && assigned && std::all_of(lights_.begin(),lights_.end(),[](auto& light){return light.enabled;});
    if(!recording && trainingDataset_.active()){if(ImGui::Button("Retry saving dataset",ImVec2(-1,0))){try{stopTraining();}catch(const std::exception& error){trainingStatus_=error.what();}}}
    else if(!recording){ImGui::BeginDisabled(!ready);if(ImGui::Button("Start recording and run",ImVec2(-1,0))){try{startTraining();}catch(const std::exception& error){trainingStatus_=error.what();}}ImGui::EndDisabled();if(!ready)ImGui::TextWrapped("Enable all traffic lights and assign each to a group (1-64) before recording.");}
    else if(ImGui::Button("Stop and finish dataset",ImVec2(-1,0))){try{stopTraining();}catch(const std::exception& error){trainingStatus_=error.what();}}
    ImGui::TextWrapped("%s",trainingStatus_.c_str());
    auto input=[&](const char* label,double& value,double low,double high){float edit=static_cast<float>(value);ImGui::TextUnformatted(label);ImGui::SetNextItemWidth(-1);if(ImGui::InputFloat((std::string("##train_")+label).c_str(),&edit) && std::isfinite(edit))value=std::clamp(static_cast<double>(edit),low,high);};
    ImGui::BeginDisabled(recording || holdTiming_.active() || policyTiming_.active());
    ImGui::Checkbox("Classification-only observations (5 per group)",&trainingPractical_);
    ImGui::TextWrapped("Classification data records queue_code (0 none, 1 short, 2 moderate, 3 long) and four controller clocks/states, with legal-action masks and duration-aware transitions. Legacy mode retains the previous 14-feature input order.");
    if(ImGui::CollapsingHeader("Camera and queue categories",ImGuiTreeNodeFlags_DefaultOpen)){
        if(ImGui::Button("50 m camera: short 15 m / moderate 35 m",ImVec2(-1,0)))queueConfig_={15,35,50,.05,false};
        if(ImGui::Button("25 m camera: short 10 m / moderate 20 m",ImVec2(-1,0)))queueConfig_={10,20,25,.05,false};
        input("Camera range upstream (m)",queueConfig_.horizon,5,2000);input("Short queue: up to (m)",queueConfig_.shortLimit,1,2000);input("Moderate queue: up to (m)",queueConfig_.moderateLimit,2,2000);
        ImGui::TextWrapped("Match this range to your real camera ROI. Recording saves it to metadata, camera_groups.csv and the named camera fields in both signal snapshots. No tracked queue = none; longer than the moderate limit = long.");
        if(ImGui::TreeNode("Signal group assignment")){for(auto& region:policyRegions_){ImGui::PushID(static_cast<int>(region.lightId));ImGui::Text("Signal ID %llu",static_cast<unsigned long long>(region.lightId));ImGui::SetNextItemWidth(-1);auto label="Group "+std::to_string(region.group+1);if(ImGui::BeginCombo("##training_group",label.c_str())){for(int g=0;g<maximumSignalGroups;++g){auto text="Group "+std::to_string(g+1);if(ImGui::Selectable(text.c_str(),region.group==g)){region.group=g;auto light=std::find_if(lights_.begin(),lights_.end(),[&](const auto& l){return l.id==region.lightId;});if(light!=lights_.end() && light->trJunction>=0){light->trGroup=g;simulation_.setTrafficLights(lights_);}}}ImGui::EndCombo();}ImGui::PopID();}ImGui::TreePop();}
    }
    if(ImGui::CollapsingHeader("Hold / switch and final Tr",ImGuiTreeNodeFlags_DefaultOpen)){
        ImGui::PushID("Hold switch Tg");greenCountdownControl();ImGui::PopID();
        ImGui::Checkbox("Enforce maximum red before forced switch",&trainingMaxRedEnabled_);
        ImGui::BeginDisabled(!trainingMaxRedEnabled_);input("Maximum red before forced switch (s)",trainingMaxRed_,5,3600);ImGui::EndDisabled();
        if(!trainingMaxRedEnabled_)ImGui::TextWrapped("Maximum-red switching is off. Hold continues until an accepted request; minimum green, Tg, yellow and full Tr still apply.");
        input("Tr: final all-red clearance (s)",trainingTr_,.1,120);input("Yellow before Tr (s)",trainingYellow_,.1,30);input("Minimum green (s)",trainingMinGreen_,0,120);input("Decision interval (s)",trainingDecisionInterval_,.1,60);input("Penalty per actual switch",trainingSwitchPenalty_,0,100);
        ImGui::Checkbox("Random hold / switch exploration",&trainingRandomActions_);
        ImGui::TextWrapped("After minimum green, an accepted switch commits to Tg while still green, then yellow, then the full all-red Tr. Requests cannot cancel or restart these timers. Practical recording waits until control is available again; voluntary requests require a red group with queue_code > 0. Hold stays available; when enabled, maximum-red relief can still serve empty groups.");
    }
    if(ImGui::CollapsingHeader("Random spawn rates")){
        ImGui::Checkbox("Randomize every spawn node independently",&trainingRandomSpawns_);int seed=static_cast<int>(demandConfig_.seed);if(ImGui::InputInt("Seed",&seed))demandConfig_.seed=static_cast<std::uint32_t>(std::max(0,seed));
        input("Minimum rate (vehicles/s)",demandConfig_.minimum,.000001,100);input("Maximum rate (vehicles/s)",demandConfig_.maximum,.000001,100);input("Rate changes: minimum interval (s)",demandConfig_.changeMin,.1,3600);input("Rate changes: maximum interval (s)",demandConfig_.changeMax,.1,3600);input("Probability of a quiet period",demandConfig_.zeroProbability,0,1);
        ImGui::TextWrapped("Rates are log-uniform with optional zero-demand periods. Arrivals are Poisson. Equal seeds reproduce the same scenario.");
    }
    ImGui::EndDisabled();
    if(holdTiming_.active()){
        ImGui::BeginDisabled(trainingRandomActions_ || policyHoldEnabled_ || !holdTiming_.decisionReady(simulation_.seconds()));
        auto action=[&](const char* label,int group){auto available=trainingSnapshot();ImGui::BeginDisabled(trainingPractical_ && group>=0 && !available.actionMask[group]);if(ImGui::Button(label,ImVec2(-1,0))){auto next=trainingSnapshot();if(next.time>trainingPrevious_.time)trainingRecorder_.transition(trainingPrevious_,trainingAction_,next,false,trainingForced_);trainingPrevious_=next;trainingAction_=group;trainingNextDecision_=simulation_.seconds()+trainingDecisionInterval_;trainingForced_=false;holdTiming_.request(group);}ImGui::EndDisabled();};
        action("Hold current allocation",-1);for(int group:holdTiming_.groups()){auto label="Request group "+std::to_string(group+1)+" green";action(label.c_str(),group);}ImGui::EndDisabled();
    }
    auto snapshot=trainingSnapshot();ImGui::SeparatorText("Live camera observations");
    for(std::size_t group=0;group<snapshot.groups.size();++group){auto& q=snapshot.groups[group];ImGui::Text("Group %zu: %s (%.1f m)",group+1,queueCategoryName(q.category),q.metres);ImGui::Text("%s for %.1f s | red %.1f s",q.phase==0?"RED":q.phase==1?"YELLOW":q.phase==2?"GREEN":"MIXED",q.phaseAge,q.redAge);if(q.tgCountdown>=0)ImGui::Text("Tg: green countdown remaining: %.1f s",q.tgCountdown);if(q.countdown>=0)ImGui::Text("Final Tr remaining: %.1f s",q.countdown);ImGui::Text("Wait min / max: %.1f / %.1f s",q.wait.minimum,q.wait.maximum);ImGui::Text("Median / mean: %.1f / %.1f s",q.wait.median,q.wait.mean);ImGui::TextDisabled("%d vehicle wait samples%s",q.wait.count,q.cameraLimit?" | camera limit reached":"");}
    if(randomDemand_.active())for(auto& source:randomDemand_.sources())ImGui::Text("Spawn N%d: %.3f vehicles/s",source.node,source.rate);
}
}
