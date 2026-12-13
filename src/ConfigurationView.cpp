#include "traffic/SimulationView.hpp"
#include "traffic/ConfigurationBundle.hpp"
#include "imgui.h"
#include <algorithm>
#include <cmath>
#include <cctype>
#include <cstdio>
#include <iomanip>
#include <limits>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <type_traits>
#include <windows.h>
#include <commdlg.h>

namespace traffic
{
    namespace
    {
        using Values = std::map<std::string, std::string>;
        struct Fields
        {
            Values &values;
            bool reading;
            template <class T>
            void operator()(const std::string &key, T &value, double low = -1e100, double high = 1e100)
            {
                if (reading)
                {
                    const auto found = values.find(key);
                    if (found == values.end())
                        throw std::runtime_error("Configuration is missing " + key);
                    std::istringstream in(found->second);
                    in.imbue(std::locale::classic());
                    if constexpr (std::is_enum_v<T>)
                    {
                        int decoded;
                        if (!(in >> decoded))
                            throw std::runtime_error("Invalid " + key);
                        value = static_cast<T>(decoded);
                    }
                    else if (!(in >> value))
                        throw std::runtime_error("Invalid " + key);
                    in >> std::ws;
                    if (!in.eof())
                        throw std::runtime_error("Unexpected value in " + key);
                }
                const auto number = static_cast<double>(value);
                if (!std::isfinite(number) || number < low || number > high)
                    throw std::runtime_error("Configuration value out of range: " + key);
                if (!reading)
                {
                    std::ostringstream out;
                    out.imbue(std::locale::classic());
                    out << std::setprecision(17);
                    if constexpr (std::is_enum_v<T>)
                        out << static_cast<int>(value);
                    else
                        out << value;
                    values[key] = out.str();
                }
            }
            template <std::size_t N>
            void operator()(const std::string &key, char (&value)[N])
            {
                if (reading)
                {
                    const auto found = values.find(key);
                    if (found == values.end() || found->second.size() >= N || found->second.find('\0') != std::string::npos)
                        throw std::runtime_error("Invalid configuration text: " + key);
                    std::snprintf(value, N, "%s", found->second.c_str());
                }
                else
                    values[key] = value;
            }
        };
        std::string encode(const Values &values)
        {
            std::ostringstream out;
            out.imbue(std::locale::classic());
            for (const auto &[key, value] : values)
                out << key << ' ' << std::quoted(value) << '\n';
            return out.str();
        }
        Values decode(const std::string &bytes)
        {
            if (bytes.size() > 16 * 1024 * 1024)
                throw std::runtime_error("Configuration settings are too large");
            std::istringstream in(bytes);
            Values values;
            std::string key, value;
            while (in >> key)
            {
                if (key.size() > 128 || !(in >> std::quoted(value)) || value.size() > 8192 || !values.emplace(key, value).second || values.size() > 100000)
                    throw std::runtime_error("Invalid configuration settings");
            }
            if (!in.eof())
                throw std::runtime_error("Incomplete configuration settings");
            return values;
        }
        std::string encodeMap(const Map &map)
        {
            std::ostringstream out;
            out.imbue(std::locale::classic());
            out << std::setprecision(17) << map.width << ' ' << map.height << ' ' << map.metersPerPixel << '\n';
            for (std::size_t i = 0; i < map.tiles.size();)
            {
                auto end = i + 1;
                while (end < map.tiles.size() && map.tiles[end] == map.tiles[i])
                    ++end;
                out << static_cast<int>(map.tiles[i]) << ' ' << end - i << '\n';
                i = end;
            }
            return out.str();
        }
        Map decodeMap(const std::string &bytes)
        {
            std::istringstream in(bytes);
            in.imbue(std::locale::classic());
            int width, height;
            double scale;
            if (!(in >> width >> height >> scale) || width < 1 || height < 1 || static_cast<std::uint64_t>(width) * height > 16000000 || !std::isfinite(scale) || scale < .01 || scale > 100)
                throw std::runtime_error("Invalid embedded map dimensions");
            const auto total = static_cast<std::size_t>(width) * height;
            std::vector<Tile> tiles;
            tiles.reserve(total);
            int type;
            std::uint64_t count;
            while (tiles.size() < total)
            {
                if (!(in >> type >> count) || type < 0 || type > static_cast<int>(Tile::Divider) || count < 1 || count > total - tiles.size())
                    throw std::runtime_error("Invalid embedded map pixels");
                tiles.insert(tiles.end(), static_cast<std::size_t>(count), static_cast<Tile>(type));
            }
            in >> std::ws;
            if (!in.eof())
                throw std::runtime_error("Unexpected embedded map data");
            return Map(width, height, std::move(tiles), scale);
        }
        std::string chooseConfiguration(bool save, const char *initial)
        {
            auto wide = [](const char *text)
            {int n=MultiByteToWideChar(CP_UTF8,0,text,-1,nullptr,0);std::wstring value(n,L'\0');MultiByteToWideChar(CP_UTF8,0,text,-1,value.data(),n);return value; };
            wchar_t path[32768]{};
            const auto start = wide(initial);
            if (start.size() < 32768)
                std::copy(start.begin(), start.end(), path);
            OPENFILENAMEW dialog{};
            dialog.lStructSize = sizeof(dialog);
            dialog.hwndOwner = GetActiveWindow();
            dialog.lpstrFile = path;
            dialog.nMaxFile = 32768;
            dialog.lpstrDefExt = L"traffic";
            dialog.lpstrFilter = L"Traffic Lab configuration\0*.traffic\0All files\0*.*\0\0";
            dialog.Flags = OFN_EXPLORER | OFN_NOCHANGEDIR | OFN_PATHMUSTEXIST | (save ? OFN_OVERWRITEPROMPT : OFN_FILEMUSTEXIST);
            if (!(save ? GetSaveFileNameW(&dialog) : GetOpenFileNameW(&dialog)))
            {
                if (CommDlgExtendedError())
                    throw std::runtime_error("Cannot open configuration file dialog");
                return {};
            }
            int n = WideCharToMultiByte(CP_UTF8, 0, path, -1, nullptr, 0, nullptr, nullptr);
            std::string result(n, '\0');
            WideCharToMultiByte(CP_UTF8, 0, path, -1, result.data(), n, nullptr, nullptr);
            result.pop_back();
            return result;
        }
        const char *families[]{"Auto", "MAPPO", "IPPO", "QMIX", "IDQN", "MPLight", "CoLight", "PressLight", "MA2C", "DQN", "DuelingDQN"};
        bool modelFilename(const std::string &name)
        {
            auto extension = std::filesystem::u8path(name).extension().u8string();
            std::transform(extension.begin(), extension.end(), extension.begin(), [](unsigned char c)
                           { return static_cast<char>(std::tolower(c)); });
            return extension == ".pt" || extension == ".pth" || extension == ".torchscript" || extension == ".onnx";
        }
    }

    template <class A>
    void SimulationView::configurationFields(A &a)
    {
#define F(value) a(#value, value)
#define R(value, low, high) a(#value, value, low, high)
        R(engine_, 0, 1);
        F(seed_);
        R(maximumVehicles_, 1, 1000000);
        F(automatic_);
        R(clockMode_, 0, 1);
        R(timeScale_, .01, 1000);
        R(manualStepSeconds_, .001, 86400);
        R(collisionWorkers_, 1, 4096);
        R(metersPerPixel_, .01, 100);
        F(simulationDisplay_);
        F(showClearance_);
        F(routes_);
        F(showInspector_);
        F(includeCompletedStops_);
        R(mapZoom_, .01, 100);
        F(mapPan_.x);
        F(mapPan_.y);
        R(workspace_, 0, 10);
        R(selectedKind_, 0, vehicleKindCount - 1);
        R(selectedLight_, -1, 10000);
        F(mapPath_);
        F(laneFile_);
        F(savePath_);
        F(trainingDirectory_);
        F(trainingAppend_);
        F(resultsPath_);
        F(resultLabel_);
        F(resultNotes_);
        F(testResultsPath_);
        F(routing_.rtsStyle);
        F(routing_.lookAhead);
        F(routing_.localInterval);
        F(routing_.congestionWeight);
        F(routing_.spreadAtSignals);
        F(routing_.refreshMovingRoutes);
        F(routing_.movingRefreshInterval);
        F(flow_.predictiveJunctions);
        F(flow_.sublanes);
        F(flow_.lateralResolution);
        F(flow_.lateralGap);
        F(flow_.compactAdmission);
        F(flow_.swapStarvedPriorities);
        F(flow_.priorityWaitSeconds);
        F(stuckVehicleSettings_.enabled);
        F(stuckVehicleSettings_.timeoutSeconds);
        F(stuckVehicleSettings_.junctionEnabled);
        F(stuckVehicleSettings_.junctionTimeoutSeconds);
        F(gridlockEscape_.enabled);
        F(gridlockEscape_.afterSeconds);
        F(gridlockEscape_.overlapAfterSeconds);
        F(gridlockEscape_.speed);
        F(gridlockEscape_.allowOverlap);
        F(trafficRecoverySettings_.enabled);
        F(trafficRecoverySettings_.stopSeconds);
        F(trafficRecoverySettings_.radius);
        F(urbanTraffic_.enabled);
        F(urbanTraffic_.motorbikeHeadway);
        F(urbanTraffic_.otherHeadway);
        F(urbanTraffic_.predictionSeconds);
        F(urbanTraffic_.filterSpeed);
        F(urbanTraffic_.lateralAcceleration);
        F(tugSettings_.enabled);
        F(tugSettings_.alwaysOn);
        F(tugSettings_.afterStopSeconds);
        F(tugSettings_.strengthNewtons);
        F(tugSettings_.damping);
        F(tugSettings_.maximumSpeed);
        F(tugSettings_.lookAhead);
        F(tugSettings_.arrivalRadius);
        F(turnNegotiation_.enabled);
        F(turnNegotiation_.creepSpeed);
        F(turnNegotiation_.lookAhead);
        F(turnNegotiation_.noProgressTimeout);
        F(queueConfig_.horizon);
        F(queueConfig_.shortLimit);
        F(queueConfig_.moderateLimit);
        F(queueConfig_.stoppedSpeed);
        F(queueConfig_.byCount);
        F(demandConfig_.seed);
        F(demandConfig_.minimum);
        F(demandConfig_.maximum);
        F(demandConfig_.changeMin);
        F(demandConfig_.changeMax);
        F(demandConfig_.zeroProbability);
        F(trainingEpisodes_.randomizeSpeedFactor);
        R(trainingEpisodes_.minimumSpeedFactor, .1, 5);
        R(trainingEpisodes_.maximumSpeedFactor, .1, 5);
        F(trainingEpisodes_.automaticReset);
        F(trainingEpisodes_.randomizeVehicleLimit);
        F(trainingEpisodes_.randomizeSeed);
        R(trainingEpisodes_.duration, .1, 86400);
        R(trainingEpisodes_.minimumVehicles, 1, 10000);
        R(trainingEpisodes_.maximumVehicles, 1, 10000);
        F(trainingLateSelection_);
        F(trainingSeparateCameras_);
        R(trainingGroupOrder_, 0, 1);
        F(trainingPractical_);
        F(trainingMaxRedEnabled_);
        R(trainingMaxRed_, 5, 3600);
        R(trainingTr_, .1, 120);
        R(trainingYellow_, .1, 30);
        R(trainingMinGreen_, 0, 120);
        R(trainingTg_, 0, 120);
        R(trainingDecisionInterval_, .1, 60);
        R(trainingSwitchPenalty_, 0, 100);
        F(trainingRandomActions_);
        F(trainingRandomSpawns_);
        F(policyPath_);
        F(policyPython_);
        R(policyFamily_, 0, 10);
        R(policyInterval_, .1, 60);
        R(policyYellow_, .1, 30);
        R(policyClearance_, .1, 120);
        F(policyShowRegions_);
        F(policyRestoreCamera_);
        F(configurationIncludeWeights_);
        F(testConfig_.controller);
        F(testConfig_.stop);
        F(testConfig_.seed);
        F(testConfig_.repeats);
        F(testConfig_.maximumVehicles);
        F(testConfig_.incrementSeed);
        F(testConfig_.duration);
        F(testConfig_.peakMinimum);
        F(testConfig_.peakMaximum);
        F(testConfig_.rateInterval);
        F(testConfig_.completedTarget);
        F(normalFixedGreen_);
        F(normalFixedYellow_);
        F(normalTrDraft_);
        F(normalTgDraft_);
        F(laneWidth_);
        F(laneSpeed_);
        F(stopLineLength_);
        F(verticalLine_);
        F(newRoadType_);
        F(newRoadLanes_);
        F(nextPointWidth_);
        F(newWidth_);
        F(newHeight_);
        F(brushWidth_);
        F(sectionBegin_);
        F(sectionEnd_);
        F(openingBegin_);
        F(openingEnd_);
        F(sectionDirection_);
        F(sectionLane_);
        F(sectionEnter_);
        F(sectionExit_);
        F(spawnMixDirty_);
        for (int i = 0; i < vehicleKindCount; ++i)
        {
            const auto k = "vehicle." + std::to_string(i) + ".";
            auto &p = profiles_[i];
            a(k + "length.mean", p.length.mean);
            a(k + "length.sd", p.length.stdDev);
            a(k + "width.mean", p.width.mean);
            a(k + "width.sd", p.width.stdDev);
            a(k + "distance.mean", p.distance.mean);
            a(k + "distance.sd", p.distance.stdDev);
            a(k + "speed.mean", p.motion.speedMean);
            a(k + "speed.sd", p.motion.speedStdDev);
            a(k + "acceleration.mean", p.motion.accelerationMean);
            a(k + "acceleration.sd", p.motion.accelerationStdDev);
            a(k + "weight", p.weight);
            a(k + "minGap", p.minGap);
            a(k + "tau", p.tau);
            a(k + "deceleration", p.deceleration);
            a(k + "emergencyDeceleration", p.emergencyDeceleration);
            a(k + "lateralMinGap", p.lateralMinGap);
            a(k + "draft_share", spawnMix_[i], 0, 100);
        }
        std::size_t count = policyRegions_.size();
        a("regions.count", count, 0, 10000);
        if (a.reading)
            policyRegions_.resize(count);
        for (std::size_t i = 0; i < count; ++i)
        {
            auto &r = policyRegions_[i];
            const auto k = "region." + std::to_string(i) + ".";
            a(k + "id", r.lightId);
            a(k + "group", r.group, 0, maximumSignalGroups - 1);
            a(k + "depth", r.depth, .1, 2000);
            a(k + "width", r.width, 0, 2000);
        }
#undef F
#undef R
    }

    void SimulationView::validateConfigurationSettings() const
    {
        if (static_cast<int>(testConfig_.controller) < 0 || static_cast<int>(testConfig_.controller) > 2 || static_cast<int>(testConfig_.stop) < 0 || static_cast<int>(testConfig_.stop) > 2)
            throw std::runtime_error("Invalid test mode");
        testConfig_.validate();
        trainingEpisodes_.validate();
        if (trainingEpisodes_.randomizeSpeedFactor)
        {
            trainingSpeedProfiles(profiles_, trainingEpisodes_.minimumSpeedFactor);
            trainingSpeedProfiles(profiles_, trainingEpisodes_.maximumSpeedFactor);
        }
        if (trainingMaxRedEnabled_ && trainingMaxRed_ < trainingTr_ + trainingMinGreen_)
            throw std::runtime_error("Maximum red must allow Tr and minimum green");
        SignalWaitTracker queue;
        queue.update(lights_, {}, policyRegions_, 0, queueConfig_);
        if (trainingPractical_ && (queueConfig_.byCount || queueConfig_.shortLimit <= 0 || queueConfig_.moderateLimit >= queueConfig_.horizon))
            throw std::runtime_error("Invalid classifier camera cutoffs");
        RandomDemand demand;
        demand.begin({}, demandConfig_);
        Simulation check(source_, static_cast<unsigned>(seed_));
        check.setRoutingSettings(routing_);
        check.setTrafficFlowSettings(flow_);
        check.setStuckVehicleSettings(stuckVehicleSettings_);
        check.setGridlockEscapeSettings(gridlockEscape_);
        check.setTrafficRecoverySettings(trafficRecoverySettings_);
        check.setUrbanTrafficSettings(urbanTraffic_);
        check.setTugSettings(tugSettings_);
        check.setTurnNegotiationSettings(turnNegotiation_);
        double weight = 0;
        for (int i = 0; i < vehicleKindCount; ++i)
        {
            check.setProfile(static_cast<VehicleKind>(i), profiles_[i]);
            weight += profiles_[i].weight;
        }
        if (weight <= 0)
            throw std::runtime_error("Vehicle spawn distribution must have a positive total");
    }
    void SimulationView::saveConfiguration(const std::string &path)
    {
        if (path.empty())
            throw std::runtime_error("Choose a configuration filename");
        if (path.size() >= sizeof(configurationPath_))
            throw std::runtime_error("Configuration path is too long");
        if (editorActionActive() || turnDirty_)
            throw std::runtime_error("Finish or cancel the current map/lane edit before saving configuration");
        if (configurationPolicyPending_ || (policyRuntime_.busy() && !policyRuntime_.loaded()))
            throw std::runtime_error("Wait for policy loading to finish before saving configuration");
        Values values;
        Fields fields{values, false};
        configurationFields(fields);
        validateConfigurationSettings();
        bool loaded = policyRuntime_.loaded(), enabled = policyHoldEnabled_ || policyTiming_.active();
        fields("policy.loaded", loaded);
        fields("policy.enabled", enabled);
        if (loaded && !policyPath_[0])
            throw std::runtime_error("The loaded policy has no configured weight path");
        ConfigurationBundle bundle;
        bundle["map"] = encodeMap(source_);
        auto graph = graph_;
        if (randomDemand_.active())
            for (const auto &s : randomDemand_.sources())
                if (s.node >= 0 && s.node < static_cast<int>(graph.nodes.size()))
                    graph.nodes[s.node].rate = s.originalRate;
        if (testActive_)
            for (const auto &[node, rate] : testNodes_)
                graph.nodes.at(node).rate = rate;
        std::ostringstream nodes;
        graph.save(nodes);
        bundle["nodes"] = nodes.str();
        auto lights = lights_;
        auto held = holdTiming_;
        held.stop(lights);
        auto timed = policyTiming_;
        timed.stop(lights);
        Simulation snapshot(source_, static_cast<unsigned>(seed_));
        snapshot.setTrafficLights(lights);
        std::ostringstream signals;
        snapshot.saveTrafficLights(signals);
        bundle["signals"] = signals.str();
        if (configurationIncludeWeights_ && policyPath_[0])
        {
            const auto model = std::filesystem::u8path(policyPath_);
            if (!std::filesystem::is_regular_file(model))
                throw std::runtime_error("Selected policy weights are missing; clear the path or disable Include policy weights");
            if (!modelFilename(model.u8string()))
                throw std::runtime_error("Unsupported policy weight format");
            values["model.filename"] = model.filename().u8string();
            bundle["model"] = readConfigurationAsset(model);
            for (const auto &[key, filename] : std::vector<std::pair<std::string, std::filesystem::path>>{{"model.sidecar", std::filesystem::u8path(model.u8string() + ".json")}, {"model.data", std::filesystem::u8path(model.u8string() + ".data")}, {"model.metadata", model.parent_path() / "model_meta.json"}})
                if (std::filesystem::is_regular_file(filename))
                    bundle[key] = readConfigurationAsset(filename);
        }
        bundle["settings"] = encode(values);
        saveConfigurationBundle(path, bundle);
        std::snprintf(configurationPath_, sizeof(configurationPath_), "%s", path.c_str());
        configurationStatus_ = "Saved complete setup: " + path;
        status_ = configurationStatus_;
    }

    void SimulationView::loadConfiguration(const std::string &path)
    {
        if (path.empty() || path.size() >= sizeof(configurationPath_))
            throw std::runtime_error("Choose a valid configuration filename");
        if (trainingRecorder_.active() || trainingDataset_.active() || testActive_)
            throw std::runtime_error("Finish recording/testing before loading a configuration");
        const auto bundle = loadConfigurationBundle(path);
        for (const char *key : {"map", "nodes", "signals", "settings"})
            if (!bundle.count(key))
                throw std::runtime_error(std::string("Configuration is missing ") + key);
        auto values = decode(bundle.at("settings"));
        values.try_emplace("trainingLateSelection_", "0");
        values.try_emplace("trainingGroupOrder_", "0");
        values.try_emplace("trainingSeparateCameras_", "0");
        values.try_emplace("trainingEpisodes_.automaticReset", "0");
        values.try_emplace("trainingEpisodes_.randomizeVehicleLimit", "0");
        values.try_emplace("trainingEpisodes_.randomizeSeed", "0");
        values.try_emplace("trainingEpisodes_.duration", "600");
        values.try_emplace("trainingEpisodes_.minimumVehicles", "50");
        values.try_emplace("trainingEpisodes_.maximumVehicles", "500");
        values.try_emplace("trainingEpisodes_.randomizeSpeedFactor", "0");
        values.try_emplace("trainingEpisodes_.minimumSpeedFactor", "0.8");
        values.try_emplace("trainingEpisodes_.maximumSpeedFactor", "1.2");
        Fields fields{values, true};
        // Validate into a detached view before changing the current scenario.
        SimulationView restored(nullptr, SimulationEngine::Native);
        restored.running_ = false;
        restored.configurationFields(fields);
        bool hadPolicy = false, enablePolicy = false;
        fields("policy.loaded", hadPolicy);
        fields("policy.enabled", enablePolicy);
        if (enablePolicy && !hadPolicy)
            throw std::runtime_error("Enabled policy has no saved model configuration");
        restored.source_ = decodeMap(bundle.at("map"));
        std::istringstream nodes(bundle.at("nodes"));
        restored.graph_ = NodeGraph::load(nodes);
        nodes >> std::ws;
        if (!nodes.eof())
            throw std::runtime_error("Unexpected embedded network data");
        Simulation check(restored.source_, restored.seed_);
        std::istringstream signals(bundle.at("signals"));
        check.loadTrafficLights(signals);
        restored.lights_ = check.trafficLights();
        signals >> std::ws;
        if (!signals.eof())
            throw std::runtime_error("Unexpected embedded signal data");
        if (restored.policyRegions_.size() != restored.lights_.size())
            throw std::runtime_error("Configuration camera/light counts differ");
        std::set<std::uint64_t> ids;
        for (const auto &region : restored.policyRegions_)
        {
            if (!ids.insert(region.lightId).second || std::none_of(restored.lights_.begin(), restored.lights_.end(), [&](const auto &light)
                                                                   { return light.id == region.lightId; }))
                throw std::runtime_error("Invalid saved camera identity");
        }
        restored.validateConfigurationSettings();
        // Validate all engine settings/profiles and the saved backend before committing.
        restored.reset();
        if (!restored.engineReady_)
            throw std::runtime_error("Saved setup cannot start: " + restored.status_);
        std::shared_ptr<ConfigurationAssets> assets;
        std::string modelPath = restored.policyPath_;
        if (bundle.count("model"))
        {
            const auto filename = values.find("model.filename");
            if (filename == values.end())
                throw std::runtime_error("Missing bundled model filename");
            if (!modelFilename(filename->second))
                throw std::runtime_error("Unsupported bundled policy weight format");
            assets = std::make_shared<ConfigurationAssets>();
            modelPath = assets->write(filename->second, bundle.at("model")).u8string();
            if (bundle.count("model.sidecar"))
                assets->write(filename->second + ".json", bundle.at("model.sidecar"));
            if (bundle.count("model.data"))
                assets->write(filename->second + ".data", bundle.at("model.data"));
            if (bundle.count("model.metadata"))
                assets->write("model_meta.json", bundle.at("model.metadata"));
        }
        if (modelPath.size() >= sizeof(policyPath_))
            throw std::runtime_error("Bundled model path is too long");
        if (hadPolicy)
        {
            auto filename = std::filesystem::u8path(restored.policyPython_).filename().u8string();
            std::transform(filename.begin(), filename.end(), filename.begin(), [](unsigned char c)
                           { return static_cast<char>(std::tolower(c)); });
            if (filename != "python" && filename != "python.exe" && filename != "python3" && filename != "python3.exe" && filename != "python3.13.exe")
                throw std::runtime_error("Saved policy runtime must be a Python interpreter");
        }
        restored.sumo_.reset();
        stopPolicy();
        policyRuntime_.shutdown();
        policyAlgorithm_.clear();
        running_ = false;
        configurationFields(fields);
        source_ = std::move(restored.source_);
        graph_ = std::move(restored.graph_);
        lights_ = std::move(restored.lights_);
        configurationAssets_ = std::move(assets);
        configurationPolicyPending_ = false;
        configurationEnablePolicy_ = false;
        policyKeepConfiguration_ = true;
        std::snprintf(policyPath_, sizeof(policyPath_), "%s", modelPath.c_str());
        reset();
        running_ = false;
        mapDirty_ = false;
        selectedNode_ = -1;
        pathNodes_.clear();
        laneExitEditorOpen_ = false;
        turnDirty_ = false;
        std::snprintf(configurationPath_, sizeof(configurationPath_), "%s", path.c_str());
        configurationStatus_ = "Loaded complete setup; paused at the saved seed: " + path;
        status_ = configurationStatus_;
        if (hadPolicy)
        {
            if (modelPath.empty() || !std::filesystem::is_regular_file(std::filesystem::u8path(modelPath)))
            {
                policyStatus_ = "Setup loaded; the referenced policy weight is missing. Choose its path in RL controller.";
            }
            else
            {
                configurationPolicyPending_ = true;
                configurationEnablePolicy_ = enablePolicy;
                policyStatus_ = "Restoring saved policy...";
                policyRuntime_.load(policyPython_, std::string(TRAFFIC_PROJECT_ROOT) + "/scripts/rl_policy_worker.py", policyPath_, families[policyFamily_]);
            }
        }
        else
            policyStatus_ = "Setup restored with manual/fixed-time signal control.";
    }

    void SimulationView::configurationFileAction(bool save)
    {
        try
        {
            const auto path = chooseConfiguration(save, configurationPath_);
            if (path.empty())
                return;
            if (save)
                saveConfiguration(path);
            else
                loadConfiguration(path);
        }
        catch (const std::exception &error)
        {
            configurationStatus_ = error.what();
            status_ = configurationStatus_;
        }
    }
    void SimulationView::configurationPanel()
    {
        ImGui::SeparatorText("Simulation configuration");
        ImGui::TextWrapped("Save the map, network, lights, vehicle distributions, random demand, engine and controller settings in one portable .traffic file. Loading prepares a fresh, paused run with the saved seed.");
        ImGui::TextUnformatted("Configuration file");
        ImGui::SetNextItemWidth(-1);
        ImGui::InputText("##configuration_path", configurationPath_, sizeof(configurationPath_));
        ImGui::Checkbox("Include policy weights", &configurationIncludeWeights_);
        ImGui::BeginDisabled(testActive_ || editorActionActive() || turnDirty_ || configurationPolicyPending_ || (policyRuntime_.busy() && !policyRuntime_.loaded()));
        if (ImGui::Button("Save current configuration", ImVec2(-1, 0)))
        {
            try
            {
                saveConfiguration(configurationPath_);
            }
            catch (const std::exception &e)
            {
                configurationStatus_ = e.what();
                status_ = configurationStatus_;
            }
        }
        if (ImGui::Button("Save configuration as...", ImVec2(-1, 0)))
            configurationFileAction(true);
        ImGui::EndDisabled();
        ImGui::BeginDisabled(testActive_ || trainingRecorder_.active() || trainingDataset_.active());
        if (ImGui::Button("Load configuration...", ImVec2(-1, 0)))
            configurationFileAction(false);
        if (ImGui::Button("Load from path", ImVec2(-1, 0)))
        {
            try
            {
                loadConfiguration(configurationPath_);
            }
            catch (const std::exception &e)
            {
                configurationStatus_ = e.what();
                status_ = configurationStatus_;
            }
        }
        ImGui::EndDisabled();
        if (trainingRecorder_.active() || testActive_)
            ImGui::TextWrapped("Finish recording/testing before loading another setup.");
        if (editorActionActive() || turnDirty_)
            ImGui::TextWrapped("Finish or cancel the current map/lane edit before saving.");
        ImGui::TextWrapped("%s", configurationStatus_.c_str());
    }
}
