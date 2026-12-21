#include "traffic/TrainingData.hpp"
#include "traffic/TrainingDataset.hpp"
#include "traffic/NodeGraph.hpp"
#include <filesystem>
#include <iostream>
#include <memory>
#include <sstream>
#include <iomanip>
#include <algorithm>
#include <cmath>

using namespace traffic;
namespace
{
    struct Config
    {
        std::string map, nodes, signals, output = "build/training-data", groups;
        int episodes = 10, maxVehicles = 500;
        std::uint32_t seed = 42;
        double duration = 600, interval = 1, scale = 1, maxRed = 60, tr = 8, yellow = 3, minGreen = 5, tg = 5, switchPenalty = 0;
        std::array<VehicleProfile, vehicleKindCount> profiles = vietnameseCityProfiles();
        double speedFactor = 1, roadSpeedLimit = 0;
        StuckVehicleSettings removal = defaultRLStuckVehicleSettings();
        RewardProfile rewardProfile = RewardProfile::SumMaxWaitV3;
        bool lateSelection = true;
        bool effectiveLate() const { return practical && greenHistory && lateSelection; }
        double effectiveMaxRed() const { return maxRedEnabled ? maxRed : 0.; }
        bool maxRedEnabled = true;
        GroupOrder groupOrder = GroupOrder::Free;
        bool interactive = false, append = true, practical = true, separateCameras = false, cameraTiming = false, greenHistory = true;
        QueueConfig queue{15, 35, 50, .05, false};
        DemandConfig demand;
    };
    void jsonString(std::ostream &out, const std::string &text)
    {
        out << '"';
        for (char c : text)
        {
            if (c == '"' || c == '\\')
                out << '\\' << c;
            else if (c == '\n')
                out << "\\n";
            else if (static_cast<unsigned char>(c) >= 32)
                out << c;
        }
        out << '"';
    }
    void validateRemoval(const Config &config)
    {
        if (!std::isfinite(config.removal.junctionTimeoutSeconds) || config.removal.junctionTimeoutSeconds < 1 || config.removal.junctionTimeoutSeconds > 3600)
            throw std::runtime_error("Open-junction timeout must be 1-3600 seconds");
    }
    std::array<VehicleProfile, vehicleKindCount> speedProfiles(const Config &config)
    {
        if (!std::isfinite(config.speedFactor) || config.speedFactor < .1 || config.speedFactor > 5 || !std::isfinite(config.roadSpeedLimit) || (config.roadSpeedLimit != 0 && (config.roadSpeedLimit < .1 || config.roadSpeedLimit > 50)))
            throw std::runtime_error("Speed factor must be 0.1-5; road limit must be 0 or 0.1-50 m/s");
        trainingSpeedProfiles(config.profiles, 1);
        return trainingSpeedProfiles(config.profiles, config.speedFactor);
    }
    Config episodeSettings(std::istream &input, const Config &current)
    {
        auto next = current;
        std::string key;
        double value;
        while (input >> key)
        {
            if (!(input >> value) || !std::isfinite(value))
                throw std::runtime_error("RESET settings require finite numeric values");
            if (key == "max_vehicles")
            {
                if (value < 1 || value > 10000 || value != std::floor(value))
                    throw std::runtime_error("RESET max_vehicles must be an integer in 1-10000");
                next.maxVehicles = static_cast<int>(value);
            }
            else if (key == "duration")
            {
                if (value < .1 || value > 86400)
                    throw std::runtime_error("RESET duration must be 0.1-86400 seconds");
                next.duration = value;
            }
            else if (key == "min_rate")
                next.demand.minimum = value;
            else if (key == "max_rate")
                next.demand.maximum = value;
            else if (key == "rate_change_min")
                next.demand.changeMin = value;
            else if (key == "rate_change_max")
                next.demand.changeMax = value;
            else if (key == "zero_probability")
                next.demand.zeroProbability = value;
            else if (key == "speed_factor")
                next.speedFactor = value;
            else if (key == "road_speed_limit")
                next.roadSpeedLimit = value;
            else if (key == "remove_stopped_open_junctions")
            {
                if (value != 0 && value != 1)
                    throw std::runtime_error("Open-junction deletion must be 0 or 1");
                next.removal.junctionEnabled = value == 1;
            }
            else if (key == "open_junction_timeout_s")
                next.removal.junctionTimeoutSeconds = value;
            else
            {
                bool found = false;
                for (int kind = 0; kind < vehicleKindCount; ++kind)
                {
                    if (key == "speed_mean_" + std::to_string(kind))
                    {
                        next.profiles[kind].motion.speedMean = value;
                        found = true;
                    }
                    if (key == "speed_std_" + std::to_string(kind))
                    {
                        next.profiles[kind].motion.speedStdDev = value;
                        found = true;
                    }
                }
                if (!found)
                    throw std::runtime_error("Unknown RESET setting: " + key);
            }
        }
        if (!std::isfinite(next.duration) || next.duration <= 0)
            throw std::runtime_error("RESET duration must be positive and finite");
        RandomDemand validate;
        validate.begin({}, next.demand);
        speedProfiles(next);
        validateRemoval(next);
        return next;
    }
    class Environment
    {
    public:
        Config config;
        std::unique_ptr<Simulation> sim;
        NodeGraph graph;
        std::vector<std::string> connectionWarnings;
        std::vector<TrafficLight> lights;
        std::vector<SignalRegion> regions;
        SignalWaitTracker tracker;
        RandomDemand demand;
        HoldSignalController hold;
        TrainingRecorder recorder;
        TrainingDataset dataset;
        std::mt19937 random;
        int episode = 0;
        double nextSample = 0;
        bool done = false;
        TrainingSnapshot current;
        std::uint64_t requestedSpawns = 0, insertedSpawns = 0;
        explicit Environment(Config value) : config(std::move(value)) {}
        ~Environment()
        {
            try
            {
                finish("closed");
            }
            catch (...)
            {
            }
        }
        TrainingSnapshot snapshot()
        {
            auto result = tracker.snapshot();
            result.removedOpenJunctionVehicles = sim->removedJunctionVehicles();
            hold.annotate(result, config.practical, config.practical);
            return result;
        }
        void finish(const std::string &outcome)
        {
            if (sim && recorder.active())
            {
                if (!done)
                {
                    int finalAction = current.actionMask.empty() || current.actionMask.back() ? -1 : static_cast<int>(std::find(current.actionMask.begin(), current.actionMask.end() - 1, 1) - current.actionMask.begin());
                    recorder.transition(current, finalAction, current, true, false);
                }
                tracker.finish(sim->seconds(), outcome);
                recorder.waits(tracker.takeCompleted());
                recorder.queueChanges(tracker.takeQueueChanges());
                recorder.close();
            }
            if (dataset.active())
                dataset.finish();
            done = true;
        }
        void reset(std::uint32_t seed)
        {
            validateRemoval(config);
            const auto profiles = speedProfiles(config);
            if (sim)
                finish("reset");
            config.seed = seed;
            graph = NodeGraph::load(config.nodes);
            connectionWarnings = graph.missingLaneExits();
            if (!config.interactive && !connectionWarnings.empty())
                std::cerr << "Warning: " << connectionWarnings.size() << " optional lane exits have no manual connections. Using available inferred routes. First: " << connectionWarnings.front() << '\n';
            if (config.roadSpeedLimit > 0)
                for (auto &road : graph.connections)
                    road.speed = config.roadSpeedLimit;
            auto map = Map::fromPng(config.map, config.scale);
            auto lanes = compileRoads(graph).lanes;
            validateRoadMask(lanes, map);
            sim = std::make_unique<Simulation>(map, seed);
            sim->setCollisionWorkers(1);
            sim->setLanes(std::move(lanes));
            sim->setTrafficFlowSettings({true, false, .4, .15});
            sim->setStuckVehicleSettings(config.removal);
            sim->setTrafficRecoverySettings({false, 1, 25});
            auto routing = sim->routingSettings();
            routing.rtsStyle = routing.spreadAtSignals = routing.refreshMovingRoutes = false;
            sim->setRoutingSettings(routing);
            for (int kind = 0; kind < vehicleKindCount; ++kind)
                sim->setProfile(static_cast<VehicleKind>(kind), profiles[kind]);
            sim->loadTrafficLights(config.signals);
            lights = sim->trafficLights();
            regions = defaultSignalRegions(lights);
            for (auto &region : regions)
                region.depth = config.queue.horizon;
            if (!config.groups.empty())
            {
                std::istringstream input(config.groups);
                std::string value;
                std::size_t index = 0;
                while (std::getline(input, value, ','))
                {
                    if (index >= regions.size() || (value.empty() || value.find_first_not_of("0123456789") != std::string::npos || std::stoi(value) >= maximumSignalGroups))
                        throw std::runtime_error("--groups needs one group index (0-63) per signal, sorted by signal ID");
                    regions[index++].group = std::stoi(value);
                }
                if (index != regions.size())
                    throw std::runtime_error("--groups count differs from the number of lights");
            }
            configureTrainingCameras(lights, regions, config.queue, config.practical);
            sim->setTrafficLights(lights);
            auto directory = std::filesystem::u8path(dataset.begin(config.output, config.append || episode > 0, seed));
            ++episode;
            try
            {
                auto randomized = config.demand;
                randomized.seed = seed;
                recorder.open(directory.u8string(), seed, config.queue, randomized, config.effectiveMaxRed(), config.tr, config.yellow, 0, signalGroupCount(regions), {config.practical, config.tg, config.minGreen, config.interval, config.switchPenalty, {}, config.groupOrder, config.separateCameras ? regions : std::vector<SignalRegion>{}, {}, {}, 42, config.cameraTiming, config.greenHistory, config.removal, config.rewardProfile, config.effectiveLate()});
                map.savePng((directory / "map.png").u8string());
                graph.save((directory / "network.nodes").u8string());
                sim->saveTrafficLights((directory / "map.png.signals").u8string());
                sim->saveTrafficLights((directory / "network.nodes.signals").u8string());
                std::ofstream cameras(directory / "camera_groups.csv");
                cameras << std::setprecision(17) << "signal_id,group,camera_range_m,camera_width_m\n";
                for (auto &region : regions)
                    cameras << region.lightId << ',' << region.group << ',' << config.queue.horizon << ',' << region.width << '\n';
                std::ofstream setup(directory / "environment.json");
                setup << std::setprecision(17) << "{\"meters_per_pixel\":" << config.scale << ",\"duration\":" << config.duration << ",\"decision_interval\":" << config.interval << ",\"physics_step\":0.1,\"max_vehicles\":" << config.maxVehicles << ",\"speed_factor\":" << config.speedFactor << ",\"road_speed_limit\":" << config.roadSpeedLimit << ",\"min_green\":" << config.minGreen << ",\"remove_stopped_open_junctions\":" << (config.removal.junctionEnabled ? "true" : "false") << ",\"open_junction_timeout_s\":" << config.removal.junctionTimeoutSeconds << ",\"engine\":\"Native\",\"group_rule\":\"see_camera_groups.csv\"}\n";
                std::ofstream profileFile(directory / "vehicle_profiles.csv");
                profileFile << std::setprecision(17) << "kind,speed_mean,speed_sd,speed_units\n";
                for (int kind = 0; kind < vehicleKindCount; ++kind)
                    profileFile << kind << ',' << profiles[kind].motion.speedMean << ',' << profiles[kind].motion.speedStdDev << ",m/s\n";
                tracker.reset();
                requestedSpawns = insertedSpawns = 0;
                hold.stop(lights);
                hold.begin(lights, regions, 0, config.effectiveMaxRed(), config.tr, config.yellow, config.minGreen, config.tg, config.groupOrder, config.effectiveLate());
                sim->setTrafficLights(lights);
                std::vector<DemandSource> sources;
                for (std::size_t node = 0; node < graph.nodes.size(); ++node)
                    if (graph.nodes[node].spawn)
                        sources.push_back({static_cast<int>(node), graph.nodes[node].rate});
                if (sources.empty())
                    throw std::runtime_error("Mark at least one spawn node before training");
                demand.begin(sources, randomized, 0);
                recorder.demand(demand.takeEvents());
                random.seed(seed ^ 0x51e1f00d);
                done = false;
                nextSample = 0;
                tracker.update(lights, sim->entities(), regions, 0, config.queue);
                current = snapshot();
                recorder.accrue(current);
                recorder.sample(current);
                nextSample = 1;
            }
            catch (...)
            {
                recorder.close();
                dataset.cancel();
                done = true;
                throw;
            }
        }
        TrainingSnapshot step(int action, bool &forced, std::vector<int> requests = {})
        {
            if (!sim || done)
                throw std::runtime_error("Reset the environment before stepping");
            int count = static_cast<int>(current.groups.size());
            if (action < 0 || action > count)
                throw std::runtime_error("Request an occupied group index, or group_count to hold");
            auto state = current;
            if ((config.practical || config.groupOrder == GroupOrder::Fixed) && !state.actionMask.at(action))
            {
                if (config.effectiveLate())
                    throw std::runtime_error("Action is not legal at this decision; choose from action_mask");
                action = count;
                requests.assign(count, 0);
            }
            hold.request(action == count ? -1 : action);
            forced = false;
            double target = std::min(config.duration, sim->seconds() + config.interval);
            while (sim->seconds() + 1e-9 < config.duration && (sim->seconds() + 1e-9 < target || (config.practical && !hold.decisionReady(sim->seconds()))))
            {
                double now = sim->seconds();
                if (hold.update(lights, now))
                {
                    sim->setTrafficLights(lights);
                    tracker.update(lights, sim->entities(), regions, now, config.queue);
                    current = snapshot();
                    recorder.accrue(current);
                }
                forced = forced || hold.forced();
                if (hold.selectingGreen() && now + 1e-9 >= target)
                    break;
                demand.update(now);
                recorder.demand(demand.takeEvents());
                for (auto &source : demand.sources())
                    while (demand.due(source.node, now))
                    {
                        std::vector<int> entries;
                        for (std::size_t lane = 0; lane < sim->lanes().size(); ++lane)
                            if (sim->lanes()[lane].entry && sim->lanes()[lane].sourceNode == source.node)
                                entries.push_back(static_cast<int>(lane));
                        bool inserted = false;
                        if (!entries.empty() && sim->entities().size() < static_cast<std::size_t>(config.maxVehicles))
                        {
                            int lane = entries[std::uniform_int_distribution<std::size_t>(0, entries.size() - 1)(random)];
                            inserted = sim->spawnRandomOnLane(lane);
                        }
                        ++requestedSpawns;
                        if (inserted)
                            ++insertedSpawns;
                        recorder.spawn(now, source.node, source.rate, inserted);
                    }
                double boundary = now + 1e-9 < target ? target : config.duration;
                sim->tick(std::min(.1, boundary - now));
                tracker.update(lights, sim->entities(), regions, sim->seconds(), config.queue);
                recorder.waits(tracker.takeCompleted());
                recorder.queueChanges(tracker.takeQueueChanges());
                current = snapshot();
                recorder.accrue(current);
                if (sim->seconds() + 1e-9 >= nextSample)
                {
                    recorder.sample(current);
                    nextSample += 1;
                }
            }
            done = sim->seconds() + 1e-9 >= config.duration;
            recorder.transition(state, action == count ? -1 : action, current, done, forced, requests);
            if (done)
            {
                tracker.finish(sim->seconds());
                recorder.waits(tracker.takeCompleted());
                recorder.queueChanges(tracker.takeQueueChanges());
                recorder.close();
                dataset.finish();
            }
            return state;
        }
        void response(const TrainingSnapshot *previous = nullptr, bool forced = false)
        {
            auto values = config.separateCameras ? cameraClassificationFeatures(current, regions, config.cameraTiming, config.greenHistory) : config.practical ? classificationFeatures(current, config.greenHistory)
                                                                                                                                                               : trainingFeatures(current);
            int features = config.practical ? classificationFeatureCount + (config.greenHistory ? 1 : 0) : trainingFeatureCount;
            int count = static_cast<int>(current.groups.size());
            std::cout << std::setprecision(17) << "{\"group_count\":" << count << ",\"group_order\":\"" << groupOrderName(config.groupOrder) << "\",\"active_groups\":[";
            for (std::size_t i = 0; i < hold.groups().size(); ++i)
            {
                if (i)
                    std::cout << ',';
                std::cout << hold.groups()[i];
            }
            std::cout << "],\"observation_schema\":\"" << (config.separateCameras ? (config.effectiveLate() ? "traffic_queue_cameras_v4" : config.greenHistory ? "traffic_queue_cameras_v3"
                                                                                                                                       : config.cameraTiming   ? "traffic_queue_cameras_v2"
                                                                                                                                                               : "traffic_queue_cameras_v1")
                                                           : config.practical     ? (config.effectiveLate() ? "traffic_queue_class_v3" : config.greenHistory ? "traffic_queue_class_v2"
                                                                                                                                                             : "traffic_queue_class_v1")
                                                                                  : "traffic_v2")
                      << "\",\"observation\":[";
            if (config.separateCameras)
            {
                for (std::size_t i = 0; i < values.size(); ++i)
                {
                    if (i)
                        std::cout << ',';
                    std::cout << values[i];
                }
            }
            else
                for (int group = 0; group < count; ++group)
                {
                    if (group)
                        std::cout << ',';
                    std::cout << '[';
                    for (int feature = 0; feature < features; ++feature)
                    {
                        if (feature)
                            std::cout << ',';
                        std::cout << values[group * features + feature];
                    }
                    std::cout << ']';
                }
            if (config.separateCameras)
            {
                std::cout << "],\"camera_layout\":[";
                for (std::size_t i = 0; i < regions.size(); ++i)
                {
                    if (i)
                        std::cout << ',';
                    std::cout << "{\"signal_id\":" << regions[i].lightId << ",\"group\":" << regions[i].group << '}';
                }
            }

            std::cout << "],\"controller_mode\":\"" << (config.effectiveLate() ? "late_green_v1" : "committed_v1") << "\",\"decision_kind\":\"" << (current.selectingGreen ? "select_green" : current.decisionReady ? "green"
                                                                                                                                                                                                                    : "locked")
                      << "\"";
            std::cout << ",\"reward_version\":\"" << rewardProfileName(config.rewardProfile) << "\",\"current_mean_stop_s\":" << current.currentMeanStop << ",\"mean_wait_penalty_total\":" << (config.rewardProfile == RewardProfile::SumMaxWaitV3 ? 0. : current.meanWaitPenalty) << ",\"adaptive_max_wait_penalty_total\":" << current.maxStopPenalty << ",\"mean_wait_penalty_delta\":" << (previous && config.rewardProfile != RewardProfile::SumMaxWaitV3 ? current.meanWaitPenalty - previous->meanWaitPenalty : 0) << ",\"adaptive_max_wait_penalty_delta\":" << (previous ? current.maxStopPenalty - previous->maxStopPenalty : 0);
            std::cout << ",\"current_max_stop_s\":" << current.currentMaxStop << ",\"max_wait_penalty_total\":" << ((config.rewardProfile == RewardProfile::MeanMaxWaitV2 || config.rewardProfile == RewardProfile::SumMaxWaitV3) ? current.maxStopPenalty : current.maxWaitPenalty) << ",\"max_wait_penalty_delta\":" << (previous ? ((config.rewardProfile == RewardProfile::MeanMaxWaitV2 || config.rewardProfile == RewardProfile::SumMaxWaitV3) ? current.maxStopPenalty - previous->maxStopPenalty : current.maxWaitPenalty - previous->maxWaitPenalty) : 0) << ",\"time_since_green_s\":[";
            for (int g = 0; g < count; ++g)
            {
                if (g)
                    std::cout << ',';
                std::cout << current.groups[g].sinceGreen;
            }
            auto rewards = previous ? recorder.rewards(*previous, current) : std::vector<double>(count);
            std::cout << "],\"rewards\":[";
            for (int group = 0; group < count; ++group)
            {
                if (group)
                    std::cout << ',';
                std::cout << rewards[group];
            }
            std::cout << "],\"action_mask\":[";
            for (std::size_t i = 0; i < current.actionMask.size(); ++i)
            {
                if (i)
                    std::cout << ',';
                std::cout << current.actionMask[i];
            }
            std::cout << "],\"reward\":" << (previous ? recorder.reward(*previous, current) : 0) << ",\"duration_s\":" << (previous ? current.time - previous->time : 0) << ",\"terminated\":false,\"truncated\":" << (done ? "true" : "false") << ",\"done\":" << (done ? "true" : "false") << ",\"max_red_enabled\":" << (config.effectiveMaxRed() > 0 ? "true" : "false") << ",\"forced_switch\":" << (forced ? "true" : "false") << ",\"time\":" << current.time << ",\"observed_delay_s\":" << current.observedDelay << ",\"physical_collisions\":" << sim->physicalCollisionEvents() << ",\"mean_stopped_s\":" << sim->stopStatistics().meanSeconds << ",\"max_stopped_s\":" << sim->stopStatistics().maxSeconds << ",\"arrivals\":" << sim->completed() << ",\"removed_open_junction_vehicles\":" << sim->removedJunctionVehicles() << ",\"active_vehicles\":" << sim->entities().size() << ",\"requested_spawns\":" << requestedSpawns << ",\"inserted_spawns\":" << insertedSpawns << ",\"directory\":";
            jsonString(std::cout, recorder.directory());
            if (!previous && !connectionWarnings.empty())
            {
                // Keep interactive stdout valid JSON and avoid filling an unread
                // stderr pipe across many resets. Each reset carries its warning.
                std::cout << ",\"connection_warnings\":[";
                for (std::size_t i = 0; i < connectionWarnings.size(); ++i)
                {
                    if (i) std::cout << ',';
                    jsonString(std::cout, connectionWarnings[i]);
                }
                std::cout << ']';
            }
            if (previous && config.practical && (config.effectiveLate() || config.rewardProfile == RewardProfile::SumMaxWaitV3))
            {
                std::cout << ",\"reward_discounting\":\"continuous_rate_trace_v1\",\"reward_trace\":[";
                const auto &trace = recorder.lastRewardTrace();
                for (std::size_t i = 0; i < trace.size(); ++i)
                {
                    if (i)
                        std::cout << ',';
                    std::cout << '[' << trace[i].offset << ',' << trace[i].duration << ',' << trace[i].cost << ']';
                }
                std::cout << ']';
            }
            std::cout << ",\"seed\":" << config.seed << ",\"max_vehicles\":" << config.maxVehicles << ",\"spawn_rates\":[";
            for (std::size_t i = 0; i < demand.sources().size(); ++i)
            {
                if (i)
                    std::cout << ',';
                const auto &source = demand.sources()[i];
                std::cout << "{\"node\":" << source.node << ",\"vehicles_per_s\":" << source.rate << '}';
            }
            std::cout << "],\"episode_settings\":{\"max_vehicles\":" << config.maxVehicles << ",\"duration\":" << config.duration << ",\"min_rate\":" << config.demand.minimum << ",\"max_rate\":" << config.demand.maximum
                      << ",\"rate_change_min\":" << config.demand.changeMin << ",\"rate_change_max\":" << config.demand.changeMax << ",\"zero_probability\":" << config.demand.zeroProbability << ",\"speed_factor\":" << config.speedFactor << ",\"road_speed_limit\":" << config.roadSpeedLimit << ",\"remove_stopped_open_junctions\":" << (config.removal.junctionEnabled ? "true" : "false") << ",\"open_junction_timeout_s\":" << config.removal.junctionTimeoutSeconds;
            for (int kind = 0; kind < vehicleKindCount; ++kind)
                std::cout << ",\"speed_mean_" << kind << "\":" << config.profiles[kind].motion.speedMean << ",\"speed_std_" << kind << "\":" << config.profiles[kind].motion.speedStdDev;
            std::cout << "},\"vehicle_speed_profiles\":[";
            for (int kind = 0; kind < vehicleKindCount; ++kind)
            {
                if (kind)
                    std::cout << ',';
                const auto &p = sim->profile(static_cast<VehicleKind>(kind));
                std::cout << "{\"kind\":" << kind << ",\"mean_m_s\":" << p.motion.speedMean << ",\"std_m_s\":" << p.motion.speedStdDev << '}';
            }
            double minimum = 50, maximum = 0;
            for (const auto &e : sim->entities())
            {
                minimum = std::min(minimum, e.desiredSpeed);
                maximum = std::max(maximum, e.desiredSpeed);
            }
            std::cout << "],\"desired_speed_min\":" << (sim->entities().empty() ? 0 : minimum) << ",\"desired_speed_max\":" << maximum << "}\n"
                      << std::flush;
        }
    };
    Config parse(int argc, char **argv)
    {
        Config config;
        for (int i = 1; i < argc; ++i)
        {
            std::string key = argv[i];
            if (key == "--interactive")
            {
                config.interactive = true;
                continue;
            }
            if (i + 1 == argc)
                throw std::runtime_error("Missing value for " + key);
            std::string value = argv[++i];
            if (key == "--map")
                config.map = value;
            else if (key == "--nodes")
                config.nodes = value;
            else if (key == "--signals")
                config.signals = value;
            else if (key == "--output")
                config.output = value;
            else if (key == "--append")
            {
                if (value == "true" || value == "True" || value == "1")
                    config.append = true;
                else if (value == "false" || value == "False" || value == "0")
                    config.append = false;
                else
                    throw std::runtime_error("--append must be true or false");
            }
            else if (key == "--group-order")
            {
                if (value == "free")
                    config.groupOrder = GroupOrder::Free;
                else if (value == "fixed")
                    config.groupOrder = GroupOrder::Fixed;
                else
                    throw std::runtime_error("--group-order must be free or fixed");
            }
            else if (key == "--groups")
                config.groups = value;
            else if (key == "--episodes")
                config.episodes = std::stoi(value);
            else if (key == "--duration")
                config.duration = std::stod(value);
            else if (key == "--decision-interval")
                config.interval = std::stod(value);
            else if (key == "--seed")
                config.seed = static_cast<std::uint32_t>(std::stoul(value));
            else if (key == "--max-vehicles")
                config.maxVehicles = std::stoi(value);
            else if (key == "--meters-per-pixel")
                config.scale = std::stod(value);
            else if (key == "--max-red-enabled")
            {
                if (value == "true" || value == "True" || value == "1")
                    config.maxRedEnabled = true;
                else if (value == "false" || value == "False" || value == "0")
                    config.maxRedEnabled = false;
                else
                    throw std::runtime_error("--max-red-enabled must be true or false");
            }
            else if (key == "--max-red")
                config.maxRed = std::stod(value);
            else if (key == "--tg")
                config.tg = std::stod(value);
            else if (key == "--late-selection")
            {
                if (value == "true" || value == "True" || value == "1")
                    config.lateSelection = true;
                else if (value == "false" || value == "False" || value == "0")
                    config.lateSelection = false;
                else
                    throw std::runtime_error("--late-selection must be true or false");
            }
            else if (key == "--reward-profile")
            {
                if (value == "sum_max_wait_v3")
                    config.rewardProfile = RewardProfile::SumMaxWaitV3;
                else if (value == "mean_max_wait_v2")
                    config.rewardProfile = RewardProfile::MeanMaxWaitV2;
                else if (value == "max_wait_v1")
                    config.rewardProfile = RewardProfile::MaxWaitV1;
                else if (value == "legacy")
                    config.rewardProfile = RewardProfile::Legacy;
                else
                    throw std::runtime_error("Unknown reward profile");
            }
            else if (key == "--switch-penalty")
                config.switchPenalty = std::stod(value);
            else if (key == "--observation-schema")
            {
                if (value != "cameras-timed" && value != "cameras-v2" && value != "cameras" && value != "practical" && value != "practical-v1" && value != "legacy")
                    throw std::runtime_error("Use practical or cameras-timed; legacy formats: practical-v1, cameras-v2, cameras, legacy");
                config.separateCameras = value == "cameras" || value == "cameras-timed" || value == "cameras-v2";
                config.cameraTiming = value == "cameras-timed" || value == "cameras-v2";
                config.practical = value != "legacy";
                config.greenHistory = value == "practical" || value == "cameras-timed";
            }
            else if (key == "--tr")
                config.tr = std::stod(value);
            else if (key == "--yellow")
                config.yellow = std::stod(value);
            else if (key == "--min-green")
                config.minGreen = std::stod(value);
            else if (key == "--camera-range")
                config.queue.horizon = std::stod(value);
            else if (key == "--short-limit")
                config.queue.shortLimit = std::stod(value);
            else if (key == "--moderate-limit")
                config.queue.moderateLimit = std::stod(value);
            else if (key == "--min-rate")
                config.demand.minimum = std::stod(value);
            else if (key == "--max-rate")
                config.demand.maximum = std::stod(value);
            else if (key == "--rate-change-min")
                config.demand.changeMin = std::stod(value);
            else if (key == "--rate-change-max")
                config.demand.changeMax = std::stod(value);
            else if (key == "--zero-probability")
                config.demand.zeroProbability = std::stod(value);
            else if (key == "--speed-factor")
                config.speedFactor = std::stod(value);
            else if (key == "--road-speed-limit")
                config.roadSpeedLimit = std::stod(value);
            else if (key == "--open-junction-timeout-s")
                config.removal.junctionTimeoutSeconds = std::stod(value);
            else if (key == "--remove-stopped-open-junctions")
            {
                if (value == "true" || value == "True" || value == "1")
                    config.removal.junctionEnabled = true;
                else if (value == "false" || value == "False" || value == "0")
                    config.removal.junctionEnabled = false;
                else
                    throw std::runtime_error("Open-junction deletion must be true or false");
            }
            else
            {
                bool found = false;
                for (int kind = 0; kind < vehicleKindCount; ++kind)
                {
                    if (key == "--speed-mean-" + std::to_string(kind))
                    {
                        config.profiles[kind].motion.speedMean = std::stod(value);
                        found = true;
                    }
                    if (key == "--speed-std-" + std::to_string(kind))
                    {
                        config.profiles[kind].motion.speedStdDev = std::stod(value);
                        found = true;
                    }
                }
                if (!found)
                    throw std::runtime_error("Unknown option " + key);
            }
        }
        if (config.map.empty() || config.nodes.empty() || config.signals.empty())
            throw std::runtime_error("Required: --map map.png --nodes map.nodes --signals map.png.signals");
        if (!std::isfinite(config.duration) || !std::isfinite(config.interval) || !std::isfinite(config.scale) || config.duration <= 0 || config.interval <= 0 || config.interval > 60 || config.scale <= 0 || config.episodes < 1 || config.maxVehicles < 1)
            throw std::runtime_error("Invalid episode configuration");
        speedProfiles(config);
        validateRemoval(config);
        return config;
    }
}
int main(int argc, char **argv)
{
    try
    {
        auto config = parse(argc, argv);
        Environment env(config);
        if (config.interactive)
        {
            std::string line;
            while (std::getline(std::cin, line))
            {
                try
                {
                    std::istringstream command(line);
                    std::string op;
                    command >> op;
                    if (op == "RESET")
                    {
                        std::uint32_t seed;
                        if (!(command >> seed))
                            throw std::runtime_error("RESET needs an unsigned seed");
                        auto next = episodeSettings(command, env.config);
                        next.seed = seed;
                        env.config = std::move(next);
                        env.reset(seed);
                        env.response();
                    }
                    else if (op == "STEP")
                    {
                        int action = -1;
                        if (!(command >> action))
                            throw std::runtime_error("STEP needs an action");
                        std::vector<int> requests;
                        int request;
                        while (command >> request)
                        {
                            if (request != 0 && request != 1)
                                throw std::runtime_error("Agent requests must be 0 or 1");
                            requests.push_back(request);
                        }
                        if (!requests.empty() && requests.size() != env.current.groups.size())
                            throw std::runtime_error("One agent request is required per group");
                        bool forced = false;
                        auto previous = env.step(action, forced, requests);
                        env.response(&previous, forced);
                    }
                    else if (op == "QUIT")
                    {
                        env.finish("closed");
                        break;
                    }
                    else
                        throw std::runtime_error("Use RESET seed, STEP action or QUIT");
                }
                catch (const std::exception &error)
                {
                    std::cout << "{\"error\":";
                    jsonString(std::cout, error.what());
                    std::cout << "}\n"
                              << std::flush;
                }
            }
            return 0;
        }
        std::mt19937 actions(config.seed ^ 0xa6c124u);
        for (int episode = 0; episode < config.episodes; ++episode)
        {
            actions.seed((config.seed + episode) ^ 0xa6c124u);
            env.reset(config.seed + episode);
            while (!env.done)
            {
                int roll = std::uniform_int_distribution<int>(0, 9)(actions);
                const auto &groups = env.hold.groups();
                int action = roll < 6 ? static_cast<int>(env.current.groups.size()) : groups[std::uniform_int_distribution<std::size_t>(0, groups.size() - 1)(actions)];
                if (config.practical || config.groupOrder == GroupOrder::Fixed)
                {
                    std::vector<int> legal;
                    for (int g = 0; g < static_cast<int>(env.current.actionMask.size()); ++g)
                        if (env.current.actionMask[g])
                            legal.push_back(g);
                    action = legal[std::uniform_int_distribution<std::size_t>(0, legal.size() - 1)(actions)];
                }
                bool forced = false;
                env.step(action, forced);
            }
            std::cout << "Episode " << episode << ": " << env.sim->completed() << " arrivals; " << env.recorder.directory() << '\n';
        }
        return 0;
    }
    catch (const std::exception &error)
    {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
