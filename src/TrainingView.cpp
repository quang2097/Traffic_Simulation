#include "traffic/SimulationView.hpp"
#include "imgui.h"
#include "traffic/UiWidgets.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <exception>

namespace traffic
{
    SimulationView::~SimulationView()
    {
        try
        {
            stopTesting("App closed");
            stopTraining("app_closed");
        }
        catch (...)
        {
        }
    }
    TrainingSnapshot SimulationView::trainingSnapshot() const
    {
        auto result = waitTracker_.snapshot();
        result.removedOpenJunctionVehicles = simulation_.removedJunctionVehicles();
        const bool practical = policyHoldEnabled_ ? policyRuntime_.practicalSchema() : trainingPractical_;
        holdTiming_.annotate(result, practical, policyHoldEnabled_ ? policyRuntime_.classificationSchema() : trainingPractical_);
        if (policyHoldEnabled_ && policyRuntime_.legacyGroupSchema())
            for (std::size_t g = 0; g < result.groups.size(); ++g)
                if (result.groups[g].phase != 0 || result.groups[g].category <= 0)
                    result.actionMask[g] = 0;
        return result;
    }
    void SimulationView::updateTraining()
    {
        waitTracker_.update(lights_, simulation_.entities(), policyRegions_, simulation_.seconds(), queueConfig_);
        trainingRecorder_.waits(waitTracker_.takeCompleted());
        trainingRecorder_.queueChanges(waitTracker_.takeQueueChanges());
        if (trainingRecorder_.active())
            trainingRecorder_.accrue(trainingSnapshot());
        if (trainingRecorder_.active() && simulation_.seconds() + 1e-9 >= trainingNextSample_)
        {
            trainingRecorder_.sample(trainingSnapshot());
            trainingNextSample_ = simulation_.seconds() + 1;
        }
    }
    void SimulationView::stopTraining(const std::string &outcome)
    {
        const bool wasRecording = trainingRecorder_.active();
        if (!trainingRestarting_)
            trainingBatchActive_ = false;
        policyHoldEnabled_ = false;
        std::exception_ptr failure;
        try
        {
            if (outcome == "start_failed")
            {
                trainingRecorder_.close();
                trainingDataset_.cancel();
            }
            else if (trainingRecorder_.active())
            {
                auto final = trainingSnapshot();
                int finalAction = trainingAction_;
                if (finalAction < 0 && !trainingPrevious_.actionMask.empty() && !trainingPrevious_.actionMask.back())
                    finalAction = static_cast<int>(std::find(trainingPrevious_.actionMask.begin(), trainingPrevious_.actionMask.end() - 1, 1) - trainingPrevious_.actionMask.begin());
                trainingRecorder_.transition(trainingPrevious_, finalAction, final, true, trainingForced_);
                waitTracker_.finish(simulation_.seconds(), outcome);
                trainingRecorder_.waits(waitTracker_.takeCompleted());
                trainingRecorder_.queueChanges(waitTracker_.takeQueueChanges());
                trainingRecorder_.close();
                trainingStatus_ = "Saved training run: " + trainingRecorder_.directory();
            }
            if (trainingDataset_.active())
            {
                auto root = trainingDataset_.root();
                trainingDataset_.finish();
                trainingStatus_ = "Appended training run to " + root + "/transitions.jsonl";
            }
        }
        catch (...)
        {
            failure = std::current_exception();
            trainingStatus_ = "Dataset append failed; the per-run recording is preserved. Close programs holding the CSV/JSON files and retry saving.";
        }
        if (holdTiming_.active())
        {
            holdTiming_.stop(lights_);
            simulation_.setTrafficLights(lights_);
        }
        if (randomDemand_.active())
        {
            for (auto &source : randomDemand_.sources())
                if (source.node >= 0 && source.node < static_cast<int>(graph_.nodes.size()))
                    graph_.nodes[source.node].rate = source.originalRate;
            randomDemand_.stop();
        }
        if (wasRecording && !failure && !trainingRestarting_)
            for (int kind = 0; kind < vehicleKindCount; ++kind)
                simulation_.setProfile(static_cast<VehicleKind>(kind), profiles_[kind]);
        if (failure)
            std::rethrow_exception(failure);
    }
    void SimulationView::startTraining()
    {
        if (trainingRecorder_.active())
            throw std::runtime_error("Training is already recording; use Reset training episode now");
        trainingSpeedProfiles(profiles_, 1);
        if (trainingEpisodes_.randomizeSpeedFactor)
        {
            trainingSpeedProfiles(profiles_, trainingEpisodes_.minimumSpeedFactor);
            trainingSpeedProfiles(profiles_, trainingEpisodes_.maximumSpeedFactor);
        }
        trainingEpisodeSequence_.begin(trainingEpisodes_, demandConfig_.seed, maximumVehicles_);
        trainingBatchActive_ = true;
        trainingRestarting_ = true;
        try
        {
            startTrainingEpisode();
        }
        catch (...)
        {
            trainingBatchActive_ = false;
            trainingRestarting_ = false;
            running_ = false;
            throw;
        }
        trainingRestarting_ = false;
    }
    void SimulationView::restartTrainingEpisode(const std::string &reason)
    {
        if (!trainingRecorder_.active() || !trainingBatchActive_)
            return;
        const bool resume = running_;
        trainingRestarting_ = true;
        try
        {
            stopTraining(reason);
            startTrainingEpisode();
            running_ = resume;
        }
        catch (const std::exception &error)
        {
            trainingBatchActive_ = false;
            running_ = false;
            accumulator_ = 0;
            stepBatch_.cancel();
            trainingStatus_ = std::string("Training episodes stopped: ") + error.what();
        }
        trainingRestarting_ = false;
    }
    void SimulationView::startTrainingEpisode()
    {
        if (trainingDataset_.active())
            throw std::runtime_error("Finish saving the previous dataset append before starting another run");
        if (!validateRun())
            throw std::runtime_error("Assign all lane exits before collecting training data");
        trainingEpisode_ = trainingEpisodeSequence_.next();
        maximumVehicles_ = trainingEpisode_.maximumVehicles;
        auto episodeDemand = demandConfig_;
        episodeDemand.seed = trainingEpisode_.seed;
        auto savedRegions = policyRegions_;
        stopPolicy();
        policyRuntime_.shutdown();
        policyAlgorithm_.clear();
        seed_ = static_cast<int>(episodeDemand.seed);
        const auto baseProfiles = profiles_;
        profiles_ = trainingSpeedProfiles(baseProfiles, trainingEpisode_.speedFactor);
        try
        {
            reset();
        }
        catch (...)
        {
            profiles_ = baseProfiles;
            throw;
        }
        profiles_ = baseProfiles;
        if (!engineReady_)
            throw std::runtime_error(status_);
        policyRegions_ = defaultSignalRegions(lights_);
        for (auto &region : policyRegions_)
        {
            auto saved = std::find_if(savedRegions.begin(), savedRegions.end(), [&](auto &r)
                                      { return r.lightId == region.lightId; });
            auto light = std::find_if(lights_.begin(), lights_.end(), [&](const auto &l)
                                      { return l.id == region.lightId; });
            if (saved != savedRegions.end() && light->trJunction < 0)
                region = *saved;
        }
        std::vector<DemandSource> sources;
        for (std::size_t node = 0; node < graph_.nodes.size(); ++node)
            if (graph_.nodes[node].spawn)
                sources.push_back({static_cast<int>(node), graph_.nodes[node].rate});
        if (sources.empty())
            throw std::runtime_error("Mark at least one spawn node");
        auto root = std::filesystem::u8path(trainingDirectory_);
        if (root.is_relative())
            root = std::filesystem::path(TRAFFIC_PROJECT_ROOT) / root;
        // Validate controller settings before creating files; store original signals
        // in the snapshot so the same experiment can be restarted from its seed.
        auto check = lights_;
        HoldSignalController validate;
        validate.begin(check, policyRegions_, 0, trainingMaxRedSeconds(), trainingTr_, trainingYellow_, trainingMinGreen_, trainingTg_, trainingGroupOrder_, trainingPractical_ && trainingLateSelection_);
        SignalWaitTracker validateQueue;
        validateQueue.update(lights_, {}, policyRegions_, 0, queueConfig_);
        if (trainingRandomSpawns_)
        {
            RandomDemand validateDemand;
            validateDemand.begin(sources, episodeDemand);
        }
        configureTrainingCameras(lights_, policyRegions_, queueConfig_, trainingPractical_);
        simulation_.setTrafficLights(lights_);
        auto directory = std::filesystem::u8path(trainingDataset_.begin(root.u8string(), trainingAppend_ || trainingEpisode_.index > 1, episodeDemand.seed));
        try
        {
            trainingRecorder_.open(directory.u8string(), episodeDemand.seed, queueConfig_, episodeDemand, trainingMaxRedSeconds(), trainingTr_, trainingYellow_, 0, signalGroupCount(policyRegions_), {trainingPractical_, trainingTg_, trainingMinGreen_, trainingDecisionInterval_, trainingSwitchPenalty_, {}, trainingGroupOrder_, trainingPractical_ && trainingSeparateCameras_ ? policyRegions_ : std::vector<SignalRegion>{}, trainingEpisodes_, trainingEpisode_, demandConfig_.seed, true, true, simulation_.stuckVehicleSettings(), RewardProfile::SumMaxWaitV3, trainingPractical_ && trainingLateSelection_});
            source_.savePng((directory / "map.png").u8string());
            graph_.save((directory / "network.nodes").u8string());
            simulation_.saveTrafficLights((directory / "map.png.signals").u8string());
            simulation_.saveTrafficLights((directory / "network.nodes.signals").u8string());
            std::ofstream layout(directory / "camera_groups.csv");
            layout << std::setprecision(17) << "signal_id,group,camera_range_m,camera_width_m\n";
            for (auto &region : policyRegions_)
                layout << region.lightId << ',' << region.group << ',' << queueConfig_.horizon << ',' 
                << (region.width > 0 ? region.width : length(std::find_if(lights_.begin(), lights_.end(), [&](auto &light){ return light.id == region.lightId; })->b - std::find_if(lights_.begin(), lights_.end(), [&](auto &light){ return light.id == region.lightId; })->a))
                << '\n';
            std::ofstream environment(directory / "environment.json");
            environment << std::setprecision(17) << "{\"meters_per_pixel\":" << source_.metersPerPixel << ",\"decision_interval\":" << trainingDecisionInterval_ << ",\"min_green\":" << trainingMinGreen_ << ",\"vehicle_limit\":" << maximumVehicles_ << ",\"random_spawns\":" << (trainingRandomSpawns_ ? "true" : "false") << ",\"random_actions\":" << (trainingRandomActions_ ? "true" : "false") << ",\"remove_stopped_open_junctions\":" << (stuckVehicleSettings_.junctionEnabled ? "true" : "false") << ",\"open_junction_timeout_s\":" << stuckVehicleSettings_.junctionTimeoutSeconds << ",\"engine\":\"" << (engine_ == SimulationEngine::Native ? "Native" : "SUMO") << "\"}\n";
            std::ofstream profiles(directory / "vehicle_profiles.csv");
            profiles << std::setprecision(17) << "kind,length_mean,length_sd,width_mean,width_sd,speed_mean,speed_sd,accel_mean,accel_sd,min_gap,headway,deceleration,emergency_deceleration,lateral_gap,spawn_percent\n";
            auto mix = simulation_.spawnPercentages();
            for (int kind = 0; kind < vehicleKindCount; ++kind)
            {
                const auto &p = simulation_.profile(static_cast<VehicleKind>(kind));
                profiles << kind << ',' << p.length.mean << ',' << p.length.stdDev << ',' << p.width.mean << ',' << p.width.stdDev << ',' << p.motion.speedMean << ',' << p.motion.speedStdDev << ',' << p.motion.accelerationMean << ',' << p.motion.accelerationStdDev << ',' << p.minGap << ',' << p.tau << ',' << p.deceleration << ',' << p.emergencyDeceleration << ',' << p.lateralMinGap << ',' << mix[kind] << '\n';
            }
            holdTiming_.begin(lights_, policyRegions_, 0, trainingMaxRedSeconds(), trainingTr_, trainingYellow_, trainingMinGreen_, trainingTg_, trainingGroupOrder_, trainingPractical_ && trainingLateSelection_);
            simulation_.setTrafficLights(lights_);
            if (trainingRandomSpawns_)
            {
                randomDemand_.begin(sources, episodeDemand, 0);
                trainingRecorder_.demand(randomDemand_.takeEvents());
            }
            trainingRandom_.seed(episodeDemand.seed ^ 0xa6c124u);
            trainingAction_ = -1;
            trainingNextDecision_ = 0;
            trainingNextSample_ = 1;
            trainingForced_ = false;
            waitTracker_.reset();
            updateTraining();
            trainingPrevious_ = trainingSnapshot();
            trainingRecorder_.sample(trainingPrevious_);
            running_ = true;
            trainingStatus_ = "Recording to " + directory.u8string();
        }
        catch (...)
        {
            stopTraining("start_failed");
            throw;
        }
    }
    void SimulationView::trainingPanel()
    {
        ImGui::SeparatorText("Training data");
        ImGui::TextWrapped("Record Native observations and decisions. Starting resets traffic to the chosen seed.");
        setupChecklist();
        bool recording = trainingRecorder_.active();
        ImGui::BeginDisabled(recording);
        ImGui::TextUnformatted("Output folder");
        ImGui::SetNextItemWidth(-1);
        ImGui::InputText("##training_directory", trainingDirectory_, sizeof(trainingDirectory_));
        ImGui::EndDisabled();
        ImGui::BeginDisabled(recording || trainingDataset_.active());
        ImGui::Checkbox("Append to existing dataset", &trainingAppend_);
        ImGui::EndDisabled();
        ui::help("Append preserves previous runs and adds transitions, CSVs and scenario snapshots. Turn this off to require an empty dataset folder.");
        bool assigned = !policyRegions_.empty() && policyRegions_.size() == lights_.size();
        for (const auto &region : policyRegions_)
            assigned = assigned && region.group >= 0 && region.group < maximumSignalGroups;
        bool ready = engine_ == SimulationEngine::Native && engineReady_ && laneExitsReady_ && !lights_.empty() && assigned && std::all_of(lights_.begin(), lights_.end(), [](auto &light)
                                                                                 { return light.enabled; });
        if (!recording && trainingDataset_.active())
        {
            if (ImGui::Button("Retry saving dataset", ImVec2(-1, 0)))
            {
                try
                {
                    stopTraining();
                }
                catch (const std::exception &error)
                {
                    trainingStatus_ = error.what();
                }
            }
        }
        else if (!recording)
        {
            ImGui::BeginDisabled(!ready);
            if (ui::primaryButton("Start recording and run", ImVec2(-1, 0)))
            {
                try
                {
                    startTraining();
                }
                catch (const std::exception &error)
                {
                    trainingStatus_ = error.what();
                }
            }
            ImGui::EndDisabled();
        }
        else if (ImGui::Button("Stop and finish dataset", ImVec2(-1, 0)))
        {
            try
            {
                stopTraining();
            }
            catch (const std::exception &error)
            {
                trainingStatus_ = error.what();
            }
        }
        ImGui::TextWrapped("%s", trainingStatus_.c_str());
        if (trainingRecorder_.active())
        {
            ImGui::Text("Episode %llu", static_cast<unsigned long long>(trainingEpisode_.index));
            ImGui::Text("Current seed: %u", trainingEpisode_.seed);
            ImGui::Text("Current maximum vehicles: %d", trainingEpisode_.maximumVehicles);
            ImGui::Text("Current speed factor: %.3f", trainingEpisode_.speedFactor);
            if (trainingEpisodes_.automaticReset)
                ImGui::Text("Reset in %.1f simulated seconds", std::max(0., trainingEpisodes_.duration - simulation_.seconds()));
            if (ImGui::Button("Reset training episode now", ImVec2(-1, 0)))
                restartTrainingEpisode();
        }
        auto input = [&](const char *label, double &value, double low, double high, const char *description = nullptr)
        {float edit=static_cast<float>(value);ImGui::TextUnformatted(label);if(description)ui::help(description);ImGui::SetNextItemWidth(-1);if(ImGui::InputFloat((std::string("##train_")+label).c_str(),&edit) && std::isfinite(edit))value=std::clamp(static_cast<double>(edit),low,high); };
        ImGui::BeginDisabled(recording || holdTiming_.active() || policyTiming_.active());
        if (ImGui::CollapsingHeader("Training episodes and vehicle limits", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::Checkbox("Automatically reset training episodes", &trainingEpisodes_.automaticReset);
            ImGui::BeginDisabled(!trainingEpisodes_.automaticReset);
            input("Reset after simulated seconds", trainingEpisodes_.duration, .1, 86400);
            ImGui::EndDisabled();
            ImGui::Checkbox("Randomize maximum vehicles per episode", &trainingEpisodes_.randomizeVehicleLimit);
            if (trainingEpisodes_.randomizeVehicleLimit)
            {
                if (ImGui::InputInt("Minimum vehicle limit", &trainingEpisodes_.minimumVehicles))
                    trainingEpisodes_.minimumVehicles = std::clamp(trainingEpisodes_.minimumVehicles, 1, 10000);
                trainingEpisodes_.maximumVehicles = std::max(trainingEpisodes_.maximumVehicles, trainingEpisodes_.minimumVehicles);
                if (ImGui::InputInt("Maximum vehicle limit", &trainingEpisodes_.maximumVehicles))
                    trainingEpisodes_.maximumVehicles = std::clamp(trainingEpisodes_.maximumVehicles, trainingEpisodes_.minimumVehicles, 10000);
            }
            else if (ImGui::InputInt("Maximum vehicles", &maximumVehicles_))
                maximumVehicles_ = std::clamp(maximumVehicles_, 1, 10000);
            ImGui::Checkbox("Randomize seed on each training reset", &trainingEpisodes_.randomizeSeed);
            int seed = static_cast<int>(demandConfig_.seed);
            if (ImGui::InputInt("Starting seed", &seed))
                demandConfig_.seed = static_cast<std::uint32_t>(std::max(0, seed));
            if (ImGui::TreeNode("How episode resets work"))
            {
                ImGui::TextWrapped("The starting seed reproduces the sequence. Each reset saves the episode, clears traffic and clocks, then samples the enabled settings. The vehicle limit caps the population present at once. Stop ends automatic resets.");
                ImGui::TreePop();
            }
        }
        if (ImGui::CollapsingHeader("Vehicle speed sampling"))
        {
            ImGui::TextWrapped("Desired speeds are sampled per new vehicle from its type's Gaussian distribution, clipped to 0.05-50 m/s. Zero standard deviation gives a constant desired speed. 1 m/s = 3.6 km/h. Road limits, traffic and signals still govern actual speed.");
            for (int kind = 0; kind < vehicleKindCount; ++kind)
            {
                auto &p = profiles_[kind];
                ImGui::PushID(kind);
                if (ImGui::TreeNode(vehicleName(static_cast<VehicleKind>(kind))))
                {
                    input("Mean desired speed (m/s)", p.motion.speedMean, .05, 50);
                    input("Speed standard deviation (m/s)", p.motion.speedStdDev, 0, 50);
                    ImGui::Text("Mean %.1f km/h | std dev %.1f km/h", p.motion.speedMean * 3.6, p.motion.speedStdDev * 3.6);
                    ImGui::TreePop();
                }
                ImGui::PopID();
            }
            ImGui::Checkbox("Randomize speed factor per episode", &trainingEpisodes_.randomizeSpeedFactor);
            ImGui::BeginDisabled(!trainingEpisodes_.randomizeSpeedFactor);
            input("Minimum speed factor", trainingEpisodes_.minimumSpeedFactor, .1, 5);
            input("Maximum speed factor", trainingEpisodes_.maximumSpeedFactor, trainingEpisodes_.minimumSpeedFactor, 5);
            ImGui::EndDisabled();
            trainingEpisodes_.maximumSpeedFactor = std::max(trainingEpisodes_.minimumSpeedFactor, trainingEpisodes_.maximumSpeedFactor);
            ImGui::TextWrapped("The episode factor multiplies every type's mean and standard deviation. Base profiles stay as entered; effective profiles are saved with the episode. Changes apply when recording starts.");
            if (!graph_.connections.empty())
            {
                double low = 50, high = 0;
                for (const auto &road : graph_.connections)
                {
                    low = std::min(low, road.speed);
                    high = std::max(high, road.speed);
                }
                ImGui::Text("Map road limits: %.1f-%.1f m/s", low, high);
                ImGui::TextWrapped("Edit road speeds in the network when a posted limit would cap your target speeds.");
            }
        }
        ImGui::Checkbox("Classification-only observations", &trainingPractical_);
        ImGui::BeginDisabled(!trainingPractical_);
        ImGui::Checkbox("Separate queue class for each camera", &trainingSeparateCameras_);
        ImGui::EndDisabled();
        if (ImGui::TreeNode("Observation format help"))
        {
            ImGui::TextWrapped("Each camera records a queue class (none, short, moderate, long) and its age. Group state, safety timers, green history, legal actions and transition durations accompany it. Group summaries and older model layouts remain supported. Use a new folder when changing formats.");
            ImGui::TreePop();
        }
        if (ImGui::CollapsingHeader("Camera and queue categories"))
        {
            if (ImGui::Button("50 m camera: short 15 m / moderate 35 m", ImVec2(-1, 0)))
                queueConfig_ = {15, 35, 50, .05, false};
            if (ImGui::Button("25 m camera: short 10 m / moderate 20 m", ImVec2(-1, 0)))
                queueConfig_ = {10, 20, 25, .05, false};
            input("Camera range upstream (m)", queueConfig_.horizon, 5, 2000);
            input("Short queue: up to (m)", queueConfig_.shortLimit, 1, 2000);
            input("Moderate queue: up to (m)", queueConfig_.moderateLimit, 2, 2000);
            ImGui::TextWrapped("Match this range to your real camera ROI. Recording saves it to metadata, camera_groups.csv and the named camera fields in both signal snapshots. No tracked queue = none; longer than the moderate limit = long.");
            if (ImGui::TreeNode("Signal group assignment"))
            {
                for (auto &region : policyRegions_)
                {
                    ImGui::PushID(static_cast<int>(region.lightId));
                    ImGui::Text("Signal ID %llu", static_cast<unsigned long long>(region.lightId));
                    ImGui::SetNextItemWidth(-1);
                    auto label = "Group " + std::to_string(region.group + 1);
                    if (ImGui::BeginCombo("##training_group", label.c_str()))
                    {
                        for (int g = 0; g < maximumSignalGroups; ++g)
                        {
                            auto text = "Group " + std::to_string(g + 1);
                            if (ImGui::Selectable(text.c_str(), region.group == g))
                            {
                                region.group = g;
                                auto light = std::find_if(lights_.begin(), lights_.end(), [&](const auto &l)
                                                          { return l.id == region.lightId; });
                                if (light != lights_.end() && light->trJunction >= 0)
                                {
                                    light->trGroup = g;
                                    simulation_.setTrafficLights(lights_);
                                }
                            }
                        }
                        ImGui::EndCombo();
                    }
                    ImGui::PopID();
                }
                ImGui::TreePop();
            }
        }
        ImGui::Checkbox("Choose green after clearance", &trainingLateSelection_);
        ui::help("Select the next green from fresh queues after full Tg, yellow and Tr. Fixed order and maximum-red service retain their restrictions. Older policies keep their saved decision contract.");
        if (ImGui::CollapsingHeader("Hold / switch and final Tr", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::PushID("Hold switch Tg");
            greenCountdownControl();
            ImGui::PopID();
            ImGui::Checkbox("Enforce maximum red before forced switch", &trainingMaxRedEnabled_);
            ImGui::BeginDisabled(!trainingMaxRedEnabled_);
            input("Maximum red before forced switch (s)", trainingMaxRed_, 5, 3600);
            ImGui::EndDisabled();
            if (!trainingMaxRedEnabled_)
                ImGui::TextWrapped("Maximum-red switching is off. Hold continues until an accepted request; minimum green, Tg, yellow and full Tr still apply.");
            input("All-red clearance / Tr (s)", trainingTr_, .1, 120, "All groups stay red for this full interval after yellow. The next green cannot start before clearance finishes.");
            input("Yellow before clearance (s)", trainingYellow_, .1, 30, "The full yellow interval follows Tg and precedes all-red clearance.");
            input("Minimum green (s)", trainingMinGreen_, 0, 120, "Minimum service from actual green activation before a voluntary switch can be accepted.");
            input("Decision interval (s)", trainingDecisionInterval_, .1, 60, "Simulated time between controller decisions when the safety pipeline permits them.");
            input("Penalty per actual switch", trainingSwitchPenalty_, 0, 100);
            int order = static_cast<int>(trainingGroupOrder_);
            if (ImGui::Combo("Group selection order", &order, "Free order\0Fixed cyclic order\0"))
                trainingGroupOrder_ = static_cast<GroupOrder>(order);
            ui::help("Free order permits any queued red group. Fixed order permits the next assigned group cyclically. Hold remains available; maximum-red relief can serve an empty group. Use a separate dataset for each order.");
            ImGui::Checkbox("Random hold / switch exploration", &trainingRandomActions_);
            ImGui::TextWrapped("Every switch completes: green countdown (Tg), yellow, then all-red clearance (Tr).");
            if (ImGui::TreeNode("Switching and safety help"))
            {
                ImGui::TextWrapped("After minimum green, an accepted request commits the full pipeline. Requests cannot cancel or restart it. Voluntary switching requires a queued red group. Hold stays available; enabled maximum-red relief may serve empty groups.");
                ImGui::TreePop();
            }
        }
        if (ImGui::CollapsingHeader("Random spawn rates"))
        {
            ImGui::Checkbox("Randomize every spawn node independently", &trainingRandomSpawns_);
            input("Minimum rate (vehicles/s)", demandConfig_.minimum, .000001, 100);
            input("Maximum rate (vehicles/s)", demandConfig_.maximum, .000001, 100);
            input("Rate changes: minimum interval (s)", demandConfig_.changeMin, .1, 3600);
            input("Rate changes: maximum interval (s)", demandConfig_.changeMax, .1, 3600);
            input("Probability of a quiet period", demandConfig_.zeroProbability, 0, 1);
            ImGui::TextWrapped("Rates are log-uniform with optional zero-demand periods. Arrivals are Poisson. Equal seeds reproduce the same scenario.");
        }
        ImGui::EndDisabled();
        if (!assigned)
        {
            ImGui::TextDisabled("Assign light groups to see live camera observations.");
            return;
        }
        if (holdTiming_.active())
        {
            ImGui::BeginDisabled(trainingRandomActions_ || policyHoldEnabled_ || !holdTiming_.decisionReady(simulation_.seconds()));
            auto action = [&](const char *label, int group)
            {auto available=trainingSnapshot();ImGui::BeginDisabled((trainingPractical_ || trainingGroupOrder_==GroupOrder::Fixed) && !available.actionMask[group<0?available.groups.size():group]);if(ImGui::Button(label,ImVec2(-1,0))){auto next=trainingSnapshot();if(next.time>trainingPrevious_.time)trainingRecorder_.transition(trainingPrevious_,trainingAction_,next,false,trainingForced_);trainingPrevious_=next;trainingAction_=group;trainingNextDecision_=simulation_.seconds()+trainingDecisionInterval_;trainingForced_=false;holdTiming_.request(group);}ImGui::EndDisabled(); };
            action("Hold current allocation", -1);
            for (int group : holdTiming_.groups())
            {
                auto label = "Request group " + std::to_string(group + 1) + " green";
                action(label.c_str(), group);
            }
            ImGui::EndDisabled();
        }
        auto snapshot = trainingSnapshot();
        ImGui::SeparatorText("Live camera observations");
        ImGui::Text("Current maximum stop since last light: %.1f s", snapshot.currentMaxStop);
        ImGui::Text("Current mean stop since last light: %.1f s", snapshot.currentMeanStop);
        ImGui::Text("Summed camera stopped time: %.1f vehicle-seconds", snapshot.observedDelay);
        ImGui::Text("Maximum-wait cost rate: %.2f", std::pow(snapshot.currentMaxStop / adaptiveWaitScaleSeconds, 2));
        ImGui::TextWrapped("The reward sums stopped seconds and maximum-wait urgency. New arrivals cannot dilute it. Switching has no extra penalty by default.");
        for (std::size_t group = 0; group < snapshot.groups.size(); ++group)
        {
            auto &q = snapshot.groups[group];
            ImGui::Text("Group %zu: %s (%.1f m)", group + 1, queueCategoryName(q.category), q.metres);
            ImGui::Text("Since last green started: %.1f s", q.sinceGreen);
            ImGui::Text("%s for %.1f s | red %.1f s", q.phase == 0 ? "RED" : q.phase == 1 ? "YELLOW"
                                                                         : q.phase == 2   ? "GREEN"
                                                                                          : "MIXED",
                        q.phaseAge, q.redAge);
            if (q.tgCountdown >= 0)
                ImGui::Text("Tg: green countdown remaining: %.1f s", q.tgCountdown);
            if (q.countdown >= 0)
                ImGui::Text("Final Tr remaining: %.1f s", q.countdown);
            ImGui::Text("Wait min / max: %.1f / %.1f s", q.wait.minimum, q.wait.maximum);
            ImGui::Text("Median / mean: %.1f / %.1f s", q.wait.median, q.wait.mean);
            ImGui::TextDisabled("%d vehicle wait samples%s", q.wait.count, q.cameraLimit ? " | camera limit reached" : "");
        }
        if (trainingSeparateCameras_ || (policyRuntime_.loaded() && !policyRuntime_.contract().cameras.empty()))
        {
            ImGui::SeparatorText("Individual camera queues");
            for (std::size_t group = 0; group < snapshot.groups.size(); ++group)
            {
                ImGui::Text("Group %zu cameras:", group + 1);
                for (const auto &region : policyRegions_)
                    if (region.group == static_cast<int>(group))
                    {
                        auto q = snapshot.lights.find(region.lightId);
                        if (q != snapshot.lights.end())
                            ImGui::Text("Camera %llu: %s for %.1f s", static_cast<unsigned long long>(region.lightId), queueCategoryName(q->second.category), q->second.queueAge);
                    }
            }
        }
        if (randomDemand_.active())
            for (auto &source : randomDemand_.sources())
                ImGui::Text("Spawn N%d: %.3f vehicles/s", source.node, source.rate);
    }
}
