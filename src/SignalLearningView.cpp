#include "traffic/SimulationView.hpp"
#include "imgui.h"
#include "traffic/UiWidgets.hpp"
#include <algorithm>
#include <cstdio>
#include <cmath>
#include <filesystem>
#include <windows.h>
#include <commdlg.h>

namespace traffic
{
    namespace
    {
        const char *families[]{"Auto", "MAPPO", "IPPO", "QMIX", "IDQN", "MPLight", "CoLight", "PressLight", "MA2C", "DQN", "DuelingDQN"};
        constexpr int familyCount = sizeof(families) / sizeof(families[0]);
        std::string browsePolicy(bool python)
        {
            wchar_t path[32768]{};
            OPENFILENAMEW dialog{};
            dialog.lStructSize = sizeof(dialog);
            dialog.hwndOwner = GetActiveWindow();
            dialog.lpstrFile = path;
            dialog.nMaxFile = 32768;
            dialog.lpstrFilter = python ? L"Python interpreter\0python.exe\0Executables\0*.exe\0\0" : L"Exported policies\0*.onnx;*.pt;*.pth;*.torchscript\0All files\0*.*\0\0";
            dialog.Flags = OFN_FILEMUSTEXIST | OFN_PATHMUSTEXIST | OFN_NOCHANGEDIR;
            if (!GetOpenFileNameW(&dialog))
                return {};
            int size = WideCharToMultiByte(CP_UTF8, 0, path, -1, nullptr, 0, nullptr, nullptr);
            std::string result(size, 0);
            WideCharToMultiByte(CP_UTF8, 0, path, -1, result.data(), size, nullptr, nullptr);
            result.pop_back();
            return result;
        }
    }
    void SimulationView::stopPolicy()
    {
        if (holdTiming_.active() || trainingRecorder_.active())
            stopTraining("policy_change");
        if (policyTiming_.active())
        {
            policyTiming_.stop(lights_);
            simulation_.setTrafficLights(lights_);
        }
        ++policyEpoch_;
        policyHoldEnabled_ = false;
    }
    void SimulationView::applyPolicyMetadata(const PolicyReply &c, bool includeTg, bool includeCamera)
    {
        trainingGroupOrder_ = c.groupOrder;
        if (includeTg && (c.timingMask & 1))
            trainingTg_ = c.tg;
        if (c.timingMask & 2)
            trainingMinGreen_ = c.minGreen;
        if (c.timingMask & 4)
            trainingTr_ = c.tr;
        if (c.timingMask & 8)
            trainingYellow_ = c.yellow;
        if (c.timingMask & 16)
        {
            trainingMaxRedEnabled_ = c.maxRed > 0;
            if (trainingMaxRedEnabled_)
                trainingMaxRed_ = c.maxRed;
        }
        if (c.timingMask & 32)
            policyInterval_ = trainingDecisionInterval_ = c.interval;
        if (includeCamera)
        {
            if (c.timingMask & 64)
                queueConfig_.horizon = c.camera;
            if (c.classification || c.legacyGroups)
            {
                if (c.timingMask & 128)
                    queueConfig_.shortLimit = c.shortLimit;
                if (c.timingMask & 256)
                    queueConfig_.moderateLimit = c.moderateLimit;
            }
        }
    }
    void SimulationView::enableLoadedPolicy()
    {
        if (!policyRuntime_.loaded() || policyRuntime_.busy())
            throw std::runtime_error("Load a policy and wait for its worker before enabling control");
        if (!validateRun())
            throw std::runtime_error("Fix invalid lane connections before enabling policy control");
        const auto &cameras = policyRuntime_.contract().cameras;
        if (!cameras.empty())
        {
            if (cameras.size() != policyRegions_.size())
                throw std::runtime_error("Camera count differs from the loaded model's training layout");
            for (const auto &camera : cameras)
            {
                auto found = std::find_if(policyRegions_.begin(), policyRegions_.end(), [&](const auto &r)
                                          { return r.lightId == camera.lightId; });
                if (found == policyRegions_.end() || found->group != camera.group)
                    throw std::runtime_error("Camera IDs/groups differ from the loaded model; match the recorded camera layout before enabling control");
            }
        }
        if (policyRuntime_.groupedSchema() && trainingGroupOrder_ != policyRuntime_.contract().groupOrder)
            throw std::runtime_error("Group selection order differs from the loaded policy; select the order used for training or load matching weights");
        if (policyRuntime_.groupedSchema() && !policyKeepConfiguration_)
        {
            auto settings = policyRuntime_.contract();
            settings.timingMask &= ~16; // Keep the user's maximum-red toggle/value after loading.
            applyPolicyMetadata(settings, false);
            waitTracker_.reset();
        }
        if (policyRuntime_.classificationSchema() && !(std::isfinite(queueConfig_.horizon) && std::isfinite(queueConfig_.shortLimit) && std::isfinite(queueConfig_.moderateLimit) && 0 < queueConfig_.shortLimit && queueConfig_.shortLimit < queueConfig_.moderateLimit && queueConfig_.moderateLimit < queueConfig_.horizon))
            throw std::runtime_error("Camera calibration needs 0 < short cutoff < moderate cutoff < range");
        if (policyRuntime_.trainingSchema())
        {
            holdTiming_.begin(lights_, policyRegions_, simulation_.seconds(), trainingMaxRedSeconds(), trainingTr_, trainingYellow_, trainingMinGreen_, trainingTg_, trainingGroupOrder_, policyRuntime_.contract().lateSelection);
            policyHoldEnabled_ = true;
            updateTraining();
        }
        else
            policyTiming_.begin(lights_, policyRegions_, simulation_.seconds(), policyYellow_, policyClearance_, trainingTg_);
        simulation_.setTrafficLights(lights_);
        ++policyEpoch_;
        policyNextDecision_ = simulation_.seconds();
        policyStatus_ = "Policy enabled. Press Start to advance the simulation.";
    }
    void SimulationView::pollPolicy(bool allowRequest)
    {
        // Preserve region settings by stable signal ID, including after reordering.
        auto defaults = defaultSignalRegions(lights_);
        for (auto &region : defaults)
        {
            auto old = std::find_if(policyRegions_.begin(), policyRegions_.end(), [&](const auto &r)
                                    { return r.lightId == region.lightId; });
            auto light = std::find_if(lights_.begin(), lights_.end(), [&](const auto &l)
                                      { return l.id == region.lightId; });
            if (old != policyRegions_.end())
            {
                region.depth = old->depth;
                region.width = old->width;
                if (light->trJunction < 0 || policyTiming_.active() || policyHoldEnabled_ || trainingRecorder_.active())
                    region.group = old->group;
            }
            // Grouped policies measure every approach using the shared queue ROI.
            // Keep the visible region consistent with those actual model inputs.
            if (policyRuntime_.groupedSchema())
                region.depth = queueConfig_.horizon;
        }
        policyRegions_ = std::move(defaults);
        if (workspace_ == 6 || workspace_ == 9 || policyHoldEnabled_ || policyTiming_.active())
        {
            const bool assigned = std::all_of(policyRegions_.begin(), policyRegions_.end(), [](const auto &region)
                                              { return region.group >= 0 && region.group < maximumSignalGroups; });
            if (assigned)
            {
                policyGroupObservation_ = observeSignalGroups(lights_, simulation_.entities(), policyRegions_);
                // Keep the two-group wire contract only for older policy families.
                for (int g = 0; g < signalAgentCount; ++g)
                {
                    policyObservation_.density[g] = policyGroupObservation_.density[g];
                    policyObservation_.mask[g] = policyGroupObservation_.mask[g];
                }
                policyObservation_.regions = policyGroupObservation_.regions;
            }
            else
            {
                policyGroupObservation_ = {};
                policyObservation_ = {};
            }
        }
        PolicyReply reply;
        if (policyRuntime_.poll(reply))
        {
            if (reply.kind == PolicyReply::Ready)
            {
                policyAlgorithm_ = reply.message;
                policyStatus_ = "Loaded " + reply.message + " policy. Assign groups and enable control.";
                if (!configurationPolicyPending_)
                {
                    stuckVehicleSettings_.junctionEnabled = reply.removeStoppedOpenJunctions;
                    stuckVehicleSettings_.junctionTimeoutSeconds = reply.openJunctionTimeout;
                    simulation_.setStuckVehicleSettings(stuckVehicleSettings_);
                }
                if (reply.practical || reply.legacyGroups)
                {
                    if (!configurationPolicyPending_)
                        applyPolicyMetadata(reply, true, policyRestoreCamera_);
                    waitTracker_.reset();
                    updateTraining();
                    policyStatus_ = "Loaded grouped policy. Available controller timers restored. Camera settings stay as configured unless Use camera settings on load is enabled.";
                }
                if (configurationPolicyPending_)
                {
                    configurationPolicyPending_ = false;
                    policyStatus_ = "Saved policy restored with the configuration's camera and timer settings.";
                    if (configurationEnablePolicy_)
                    {
                        configurationEnablePolicy_ = false;
                        try
                        {
                            enableLoadedPolicy();
                        }
                        catch (const std::exception &e)
                        {
                            policyStatus_ = std::string("Setup restored; policy could not enable: ") + e.what();
                        }
                    }
                }
            }
            else if (reply.kind == PolicyReply::SelectModel)
            {
                configurationPolicyPending_ = false;
                configurationEnablePolicy_ = false;
                policySelectModel_ = true;
                policyStatus_ = reply.message;
            }
            else if (reply.kind == PolicyReply::Error)
            {
                if (configurationPolicyPending_)
                {
                    configurationPolicyPending_ = false;
                    configurationEnablePolicy_ = false;
                    configurationStatus_ = "Setup loaded; saved policy could not restore: " + reply.message;
                    status_ = configurationStatus_;
                }
                if (testActive_ && !testNextTrial_ && testPlan_[testTrial_].controller == TestController::RL)
                    stopTesting("RL error: " + reply.message);
                else
                    stopPolicy();
                policyStatus_ = "Policy stopped: " + reply.message;
            }
            else if (reply.kind == PolicyReply::HoldAction && holdTiming_.active() && policyHoldEnabled_ && policyRequestEpoch_ == policyEpoch_ && policySelectionRequest_ == holdTiming_.selectingGreen())
            {
                auto state = trainingSnapshot();
                int action = -1;
                if (reply.requests.size() != static_cast<std::size_t>(policyRuntime_.groupCount()))
                {
                    if (testActive_)
                        stopTesting("RL error: wrong number of group requests");
                    else
                        stopPolicy();
                    policyStatus_ = "Policy returned the wrong number of group requests.";
                }
                else
                {
                    for (int g = 0; g < static_cast<int>(reply.requests.size()); ++g)
                        if (reply.requests[g] && g != holdTiming_.greenGroup() && (!policyRuntime_.groupedSchema() || state.actionMask[g]))
                        {
                            if (action < 0 || state.groups[g].redAge > state.groups[action].redAge)
                                action = g;
                        }
                    if (holdTiming_.decisionReady(simulation_.seconds()))
                    {
                        trainingAction_ = action;
                        const bool selecting = holdTiming_.selectingGreen();
                        holdTiming_.request(action);
                        if (selecting && action >= 0 && holdTiming_.update(lights_, simulation_.seconds()))
                        {
                            simulation_.setTrafficLights(lights_);
                            updateTraining();
                        }
                    }
                    policyStatus_ = "Action received; full Tg, yellow and Tr govern every switch.";
                }
            }
            else if (reply.kind == PolicyReply::Action && policyTiming_.active() && policyRequestEpoch_ == policyEpoch_)
            {
                try
                {
                    policyTiming_.queue(reply.green);
                    policyStatus_ = "Policy timings received; apply at the next common cycle boundary.";
                }
                catch (const std::exception &error)
                {
                    stopPolicy();
                    policyStatus_ = error.what();
                }
            }
        }
        if (allowRequest && (policyTiming_.active() || (holdTiming_.active() && policyHoldEnabled_ && holdTiming_.decisionReady(simulation_.seconds()))) && policyRuntime_.loaded() && !policyRuntime_.busy() && (simulation_.seconds() + 1e-9 >= policyNextDecision_ || holdTiming_.selectingGreen()))
        {
            policySelectionRequest_ = holdTiming_.selectingGreen();
            policyRequestEpoch_ = policyEpoch_;
            if (policyRuntime_.groupedSchema())
                policyRuntime_.requestPractical(trainingSnapshot());
            else if (policyRuntime_.trainingSchema())
                policyRuntime_.requestTraining(trainingSnapshot(), policyObservation_.mask);
            else
                policyRuntime_.request(policyObservation_);
            policyNextDecision_ = simulation_.seconds() + policyInterval_;
        }
    }
    void SimulationView::policyPanel()
    {
        ImGui::SeparatorText("RL signal controller");
        if (policyRuntime_.loaded() && policyRuntime_.groupedSchema())
            ImGui::Text("Green selection: %s", policyRuntime_.contract().lateSelection ? "after full clearance" : "committed before clearance");
        ImGui::TextWrapped("Load weights, check camera groups, then enable control. All switches complete Tg, yellow and Tr.");
        setupChecklist(true);
        auto load = [&]()
        {
            stopPolicy();
            configurationPolicyPending_ = false;
            configurationEnablePolicy_ = false;
            policyKeepConfiguration_ = false;
            policyAlgorithm_.clear();
            policyStatus_ = "Loading and validating policy...";
            policyRuntime_.load(policyPython_, std::string(TRAFFIC_PROJECT_ROOT) + "/scripts/rl_policy_worker.py", policyPath_, families[policyFamily_]);
        };
        auto changed = [&]()
        {configurationPolicyPending_=false;configurationEnablePolicy_=false;policyKeepConfiguration_=false;policyRuntime_.shutdown();policyAlgorithm_.clear();policyStatus_="Weights or model settings changed. Click Load weights."; };
        if (ImGui::CollapsingHeader("1. Load policy", ImGuiTreeNodeFlags_DefaultOpen))
        {
            ImGui::BeginDisabled(policyTiming_.active() || holdTiming_.active());
            ImGui::SetNextItemWidth(-1);
            if (ImGui::InputTextWithHint("##policy_path", "ONNX or TorchScript weights", policyPath_, sizeof(policyPath_)))
                changed();
            if (ImGui::Button("Browse weights"))
            {
                auto path = browsePolicy(false);
                if (!path.empty())
                {
                    std::snprintf(policyPath_, sizeof(policyPath_), "%s", path.c_str());
                    changed();
                }
            }
            ImGui::TextWrapped("Select exported .pt or .onnx weights. Leave Model family on Auto.");
            if (ImGui::TreeNode("Export and older notebook help"))
            {
                ImGui::TextWrapped("Notebook exports identify their layout and actions. ONNX exports also need their .data file when saved separately.");
                ImGui::TextWrapped("train.ipynb: Auto recognizes its dueling TorchScript export. For its ONNX export, choose DuelingDQN; Auto also runs it using the same joint DQN action contract. Normalization is already inside these exports.");
                ImGui::TextWrapped("train (1).ipynb is supported by DuelingDQN too, including its embedded safety mask. Match its Tr, yellow and minimum green in Training data; its supplied settings are 20 / 3 / 5 seconds.");
                ImGui::TextWrapped("train (3).ipynb: Auto loads both the newer 20-input classifier model and the saved 56-input four-group model. Keep model_meta.json beside the export when available. Review missing timers and camera calibration in Training data.");
                ImGui::TreePop();
            }
            ImGui::TextUnformatted("Model family");
            ImGui::SetNextItemWidth(-1);
            if (ImGui::Combo("##policy_family", &policyFamily_, families, familyCount))
                changed();
            ImGui::BeginDisabled(!policyPath_[0] || policyRuntime_.busy());
            if (ui::primaryButton("Load weights"))
                load();
            ImGui::EndDisabled();
            if (ImGui::TreeNode("Python runtime"))
            {
                ImGui::SetNextItemWidth(-1);
                if (ImGui::InputText("##policy_python", policyPython_, sizeof(policyPython_)))
                    changed();
                if (ImGui::Button("Choose python.exe"))
                {
                    auto path = browsePolicy(true);
                    if (!path.empty())
                    {
                        std::snprintf(policyPython_, sizeof(policyPython_), "%s", path.c_str());
                        changed();
                    }
                }
                ImGui::TextWrapped("ONNX: numpy + onnxruntime. TorchScript: numpy + torch. Export requirements are in docs/RL_CONTROLLER.md.");
                ImGui::TreePop();
            }
            ImGui::EndDisabled();
            if (policyRuntime_.loaded())
                ImGui::Text("Python worker: connected | PID %u", policyRuntime_.workerProcessId());
            else
                ImGui::TextUnformatted(policyRuntime_.busy() ? "Python worker: loading" : "Python worker: not loaded");
            ImGui::Text("Inferences: %llu | last %.1f ms", static_cast<unsigned long long>(policyRuntime_.completedInferences()), policyRuntime_.lastInferenceMilliseconds());
            if (!policyAlgorithm_.empty())
                ImGui::Text("Loaded model: %s", policyAlgorithm_.c_str());
            if (policyRuntime_.loaded() && policyRuntime_.groupedSchema())
            {
                const auto &contract = policyRuntime_.contract();
                const int groups = policyRuntime_.groupCount();
                if (!contract.cameras.empty())
                {
                    const int cameras = static_cast<int>(contract.cameras.size()), cameraFeatures = contract.cameraTiming ? 2 : 1, groupFeatures = contract.greenHistory ? 5 : 4;
                    ImGui::Text("Model input: %d cameras + %d groups = %d values", cameras, groups, cameras * cameraFeatures + groups * groupFeatures);
                }
                else
                {
                    const int features = policyRuntime_.legacyGroupSchema() ? 14 : policyRuntime_.classificationSchema() ? (contract.greenHistory ? 6 : 5)
                                                                                                                         : 8;
                    ImGui::Text("Model input: %d groups x %d features = %d", groups, features, groups * features);
                }
                ImGui::Text("Model actions: %d group requests + Hold = %d", groups, groups + 1);
                if (policyRuntime_.contract().timingMask != 511)
                    ImGui::TextWrapped("Some timer/camera settings are absent from this export. Review the configured settings in Training data before enabling control.");
            }
            ImGui::TextWrapped("%s", policyStatus_.c_str());
        }
        if (policySelectModel_)
        {
            ImGui::OpenPopup("Choose policy model");
            policySelectModel_ = false;
        }
        if (ImGui::BeginPopupModal("Choose policy model", nullptr, ImGuiWindowFlags_AlwaysAutoResize))
        {
            ImGui::TextUnformatted("The weights do not identify their model family.");
            ImGui::Combo("Model", &policyFamily_, families, familyCount);
            ImGui::BeginDisabled(policyFamily_ == 0);
            if (ImGui::Button("Load selected model"))
            {
                load();
                ImGui::CloseCurrentPopup();
            }
            ImGui::EndDisabled();
            ImGui::SameLine();
            if (ImGui::Button("Cancel"))
                ImGui::CloseCurrentPopup();
            ImGui::EndPopup();
        }
        bool enabled = std::all_of(lights_.begin(), lights_.end(), [](const auto &light)
                                   { return light.enabled; });
        bool twoGroups = std::all_of(policyRegions_.begin(), policyRegions_.end(), [](const auto &r)
                                     { return r.group < 2; });
        const bool assigned = !policyRegions_.empty() && std::all_of(policyRegions_.begin(), policyRegions_.end(), [](const auto &region)
                                                                     { return region.group >= 0 && region.group < maximumSignalGroups; });
        const int configuredGroups = assigned ? signalGroupCount(policyRegions_) : 0;
        const bool practical = policyRuntime_.groupedSchema();
        bool ready = assigned && policyRuntime_.loaded() && !policyRuntime_.busy() && !holdTiming_.active() && enabled && engine_ == SimulationEngine::Native && engineReady_ && (practical ? configuredGroups == policyRuntime_.groupCount() : (twoGroups && lights_.size() <= 4 && policyObservation_.mask[0] > 0 && policyObservation_.mask[1] > 0));
        if (!policyTiming_.active() && !policyHoldEnabled_)
        {
            ImGui::BeginDisabled(!ready);
            if (ui::primaryButton("Enable policy control", ImVec2(-1, 0)))
            {
                try
                {
                    enableLoadedPolicy();
                }
                catch (const std::exception &error)
                {
                    stopPolicy();
                    policyStatus_ = error.what();
                }
            }
            ImGui::EndDisabled();
            if (practical && configuredGroups != policyRuntime_.groupCount())
                ImGui::TextWrapped("This model needs exactly %d groups, matching its training layout.", policyRuntime_.groupCount());
            else if (!practical && lights_.size() > 4)
                ImGui::TextWrapped("Legacy policy control supports at most four physical lights across two groups.");
            else if (!enabled || !policyObservation_.mask[0] || !policyObservation_.mask[1])
                ImGui::TextWrapped("Enable every light and assign at least one to each group.");
        }
        else
        {
            if (ImGui::Button("Stop policy / restore manual timings", ImVec2(-1, 0)))
            {
                stopPolicy();
                policyStatus_ = "Manual timing restored.";
            }
            if (policyTiming_.active())
            {
                ImGui::Text("Next green: %.1f / %.1f s", policyTiming_.pending()[0], policyTiming_.pending()[1]);
                ImGui::Text("Next cycle in %.1f s", std::max(0., policyTiming_.nextCycle() - simulation_.seconds()));
            }
            else
            {
                ImGui::TextWrapped("Hold/request control active. Camera, maximum red, Tg, yellow and Tr settings are in Training data.");
                auto state = trainingSnapshot();
                for (std::size_t g = 0; g < state.groups.size(); ++g)
                {
                    if (state.groups[g].tgCountdown >= 0)
                        ImGui::Text("Group %zu Tg remaining: %.1f s", g + 1, state.groups[g].tgCountdown);
                    if (state.groups[g].countdown >= 0)
                        ImGui::Text("Group %zu Tr remaining: %.1f s", g + 1, state.groups[g].countdown);
                }
            }
        }
        if (setupFocus_ == 4)
            ImGui::SetNextItemOpen(true);
        if (ImGui::CollapsingHeader("Camera calibration for loaded policy"))
        {
            if (setupFocus_ == 4)
            {
                ImGui::SetScrollHereY(0);
                setupFocus_ = 0;
            }
            ImGui::BeginDisabled(holdTiming_.active() || policyTiming_.active() || trainingRecorder_.active() || testActive_);
            ImGui::Checkbox("Use camera settings on load", &policyRestoreCamera_);
            const auto &model = policyRuntime_.contract();
            const bool known = policyRuntime_.loaded() && policyRuntime_.groupedSchema() && (model.timingMask & 448) == 448;
            if (known)
            {
                ImGui::Text("Weight camera: %.1f m | short %.1f m | moderate %.1f m", model.camera, model.shortLimit, model.moderateLimit);
                if (ImGui::Button("Use camera settings from weights"))
                {
                    queueConfig_.horizon = model.camera;
                    queueConfig_.shortLimit = model.shortLimit;
                    queueConfig_.moderateLimit = model.moderateLimit;
                    waitTracker_.reset();
                }
            }
            else
                ImGui::TextWrapped("This weight has no complete camera calibration. Set the range and queue cutoffs to match its training dataset.");
            auto edit = [&](const char *label, double &value, double low, double high)
            {double next=value;ImGui::SetNextItemWidth(-1);ImGui::TextUnformatted(label);if(ImGui::InputDouble((std::string("##policy_camera_")+label).c_str(),&next,0,0,"%.2f",ImGuiInputTextFlags_EnterReturnsTrue) && std::isfinite(next) && low<=high){value=std::clamp(next,low,high);waitTracker_.reset();} };
            edit("Camera range upstream (m)", queueConfig_.horizon, std::max(5., queueConfig_.moderateLimit + .01), 2000);
            edit("Short queue: up to (m)", queueConfig_.shortLimit, .01, queueConfig_.moderateLimit - .01);
            edit("Moderate queue: up to (m)", queueConfig_.moderateLimit, queueConfig_.shortLimit + .01, queueConfig_.horizon - .01);
            ImGui::TextWrapped("These settings are shared with Training data and remain in effect when control starts or restarts. Stop policy control before editing. Queue-class weights cannot reveal metres unless calibration was saved with the export.");
            ImGui::EndDisabled();
        }
        if (setupFocus_ == 2)
            ImGui::SetNextItemOpen(true);
        if (ImGui::CollapsingHeader("2. Groups and density areas"))
        {
            if (setupFocus_ == 2)
            {
                ImGui::SetScrollHereY(0);
                setupFocus_ = 0;
            }
            if (policyRegions_.empty())
                ImGui::TextWrapped("Add traffic lights in the Traffic lights section to define observation areas.");
            ImGui::TextWrapped("Default: horizontal OUT directions in group 1; vertical in group 2. Adjust membership to match your junction.");
            ImGui::BeginDisabled(policyTiming_.active() || holdTiming_.active());
            for (auto &region : policyRegions_)
            {
                ImGui::PushID(static_cast<int>(region.lightId));
                auto light = std::find_if(lights_.begin(), lights_.end(), [&](const auto &l)
                                          { return l.id == region.lightId; });
                ImGui::Text("L%d (signal ID %llu)", static_cast<int>(light - lights_.begin()), static_cast<unsigned long long>(region.lightId));
                ImGui::SetNextItemWidth(-1);
                int group = region.group + 1;
                if (ImGui::InputInt("Group", &group))
                {
                    region.group = std::clamp(group - 1, 0, maximumSignalGroups - 1);
                    if (light != lights_.end() && light->trJunction >= 0)
                    {
                        light->trGroup = region.group;
                        simulation_.setTrafficLights(lights_);
                    }
                }
                float depth = static_cast<float>(region.depth), width = static_cast<float>(region.width);
                if (policyRuntime_.groupedSchema())
                    ImGui::Text("Upstream camera: %.1f m (edit Camera calibration above)", queueConfig_.horizon);
                else
                {
                    ImGui::SetNextItemWidth(-1);
                    if (ImGui::SliderFloat("##region_depth", &depth, 5, 150, "Upstream: %.1f m") && std::isfinite(depth))
                        region.depth = std::clamp(depth, 5.f, 150.f);
                }
                ImGui::SetNextItemWidth(-1);
                if (ImGui::SliderFloat("##region_width", &width, 0, 100, "Width: %.1f m (0 = stop line)") && std::isfinite(width))
                    region.width = std::clamp(width, 0.f, 100.f);
                auto found = std::find_if(policyObservation_.regions.begin(), policyObservation_.regions.end(), [&](const auto &r)
                                          { return r.lightId == region.lightId; });
                if (found != policyObservation_.regions.end())
                    ImGui::Text("%.1f%% packed | %d vehicles", 100 * found->density, found->vehicles);
                else
                    ImGui::TextDisabled("Disabled signal");
                ImGui::PopID();
            }
            ImGui::EndDisabled();
            ImGui::Checkbox("Show observation areas on map", &policyShowRegions_);
            if (ImGui::TreeNode("How density is measured"))
            {
                ImGui::TextWrapped("Density is occupied vehicle footprint area / observation rectangle area. Only OUT traffic is counted; each group's density is weighted by its observation areas.");
                ImGui::TreePop();
            }
        }
        if (assigned && ImGui::CollapsingHeader("Live policy observations"))
        {
            ImGui::Text("Open-junction cleanup: %s | %.1f s", stuckVehicleSettings_.junctionEnabled ? "on" : "off", stuckVehicleSettings_.junctionTimeoutSeconds);
            ImGui::Text("Vehicles removed in open junctions: %llu", static_cast<unsigned long long>(simulation_.removedJunctionVehicles()));
            if (!policyRuntime_.contract().cameras.empty())
            {
                ImGui::SeparatorText("Individual camera classifications");
                auto state = trainingSnapshot();
                const auto &contract = policyRuntime_.contract();
                if (contract.cameraTiming)
                    ImGui::Text("Model inputs: %zu camera classes + %zu queue ages + %zu group timer/state values", contract.cameras.size(), contract.cameras.size(), state.groups.size() * (contract.greenHistory ? 5 : 4));
                else
                    ImGui::Text("Model inputs: %zu camera classes + %zu group timer/state values", contract.cameras.size(), state.groups.size() * (contract.greenHistory ? 5 : 4));
                for (const auto &camera : contract.cameras)
                {
                    auto q = state.lights.find(camera.lightId);
                    ImGui::Text("Group %d / Camera %llu: %s for %.1f s", camera.group + 1, static_cast<unsigned long long>(camera.lightId), q == state.lights.end() ? "UNAVAILABLE" : queueCategoryName(q->second.category), q == state.lights.end() ? 0 : q->second.queueAge);
                }
            }
            if (policyRuntime_.groupedSchema())
            {
                ImGui::Text("Group selection order: %s", groupOrderName(policyRuntime_.contract().groupOrder));
                auto state = trainingSnapshot();
                ImGui::Text("Current maximum stop since last light: %.1f s", state.currentMaxStop);
                ImGui::Text("Excessive-wait penalty rate: %.2f / s", maxWaitPenaltyRate(state.currentMaxStop));
                for (std::size_t g = 0; g < state.groups.size(); ++g)
                    if (state.groups[g].phase >= 0)
                        ImGui::Text("Group %zu: last green started %.1f s ago", g + 1, state.groups[g].sinceGreen);
            }
            ImGui::SeparatorText("Agent observations");
            ImGui::Text("Configured groups: %d", configuredGroups);
            if (policyRuntime_.loaded())
            {
                ImGui::Text("Loaded policy groups: %d", policyRuntime_.groupCount());
                if (policyRuntime_.trainingSchema())
                    ImGui::TextWrapped("Density percentages below are diagnostics. The policy receives its queue, phase, timer and history features shown above.");
                else
                    ImGui::TextWrapped("This older policy uses density inputs for two groups. Its control requires a matching two-group setup.");
            }
            ImGui::SeparatorText("Group density");
            for (std::size_t group = 0; group < policyGroupObservation_.density.size(); ++group)
            {
                ImGui::Text("Group %zu: %.2f%%", group + 1, policyGroupObservation_.density[group] * 100);
                ImGui::ProgressBar(static_cast<float>(policyGroupObservation_.density[group]), ImVec2(-1, 0));
                if (!policyGroupObservation_.mask[group])
                    ImGui::TextDisabled("No enabled observation areas assigned");
            }
        }
        if (!policyRuntime_.groupedSchema() && ImGui::CollapsingHeader("Legacy policy timing"))
        {
            ImGui::BeginDisabled(policyTiming_.active());
            float interval = static_cast<float>(policyInterval_), yellow = static_cast<float>(policyYellow_), clearance = static_cast<float>(policyClearance_);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::SliderFloat("##policy_interval", &interval, 1, 30, "Decision interval: %.1f s") && std::isfinite(interval))
                policyInterval_ = std::clamp(interval, 1.f, 30.f);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::SliderFloat("##policy_yellow", &yellow, 1, 10, "Yellow: %.1f s") && std::isfinite(yellow))
                policyYellow_ = std::clamp(yellow, 1.f, 10.f);
            ImGui::SetNextItemWidth(-1);
            if (ImGui::SliderFloat("##policy_clearance", &clearance, .5f, 10, "All-red clearance: %.1f s") && std::isfinite(clearance))
                policyClearance_ = std::clamp(clearance, .5f, 10.f);
            ImGui::EndDisabled();
        }
    }
}
