#pragma once
#include "traffic/SignalLearning.hpp"
#include "traffic/TrainingEpisodes.hpp"
#include <fstream>
#include <map>
#include <optional>
#include <random>
#include <set>

namespace traffic
{
    enum class GroupOrder
    {
        Free,
        Fixed
    };
    inline const char *groupOrderName(GroupOrder order) { return order == GroupOrder::Fixed ? "fixed" : "free"; }
    struct QueueConfig
    {
        double shortLimit = 15, moderateLimit = 35, horizon = 50, stoppedSpeed = .05;
        bool byCount = false;
    };
    struct WaitSummary
    {
        int count = 0;
        double minimum = 0, maximum = 0, median = 0, mean = 0;
    };
    struct QueueFeatures
    {
        int category = 0, vehicles = 0, phase = -1;
        bool cameraLimit = false;
        double metres = 0, phaseAge = 0, redAge = 0, countdown = -1, density = 0;
        WaitSummary wait;
        int visibleVehicles = 0;
        double tgCountdown = -1, flowRate = 0;
        double queueAge = 0, queueChanged = 0;
        double sinceGreen = 0, lastGreenAt = -1;
    };
    struct WaitEpisode
    {
        std::uint64_t episode = 0, vehicle = 0, light = 0;
        int group = 0, bursts = 0;
        double firstStop = 0, end = 0, wait = 0;
        std::string outcome;
    };
    struct QueueChange
    {
        std::uint64_t light = 0;
        int group = 0, previous = 0, current = 0;
        double time = 0, previousDuration = 0;
    };
    struct TrainingSnapshot
    {
        double time = 0, totalWait = 0, observedDelay = 0;
        double currentMaxStop = 0, maxWaitPenalty = 0;
        double currentMeanStop = 0, meanWaitPenalty = 0, maxStopPenalty = 0;
        std::vector<double> totalWaitByGroup = std::vector<double>(2), observedDelayByGroup = std::vector<double>(2);
        std::vector<QueueFeatures> groups = std::vector<QueueFeatures>(2);
        std::map<std::uint64_t, QueueFeatures> lights;
        std::vector<int> actionMask;
        std::uint64_t switches = 0;
        std::uint64_t removedOpenJunctionVehicles = 0;
        bool decisionReady = false, selectingGreen = false;
    };
    const char *queueCategoryName(int category);
    constexpr int trainingFeatureCount = 14;
    std::vector<double> trainingFeatures(const TrainingSnapshot &snapshot);
    constexpr int practicalFeatureCount = 8;
    std::vector<double> practicalFeatures(const TrainingSnapshot &snapshot);
    constexpr int classificationFeatureCount = 5;
    std::vector<double> classificationFeatures(const TrainingSnapshot &snapshot, bool greenHistory = false);
    std::vector<double> cameraClassificationFeatures(const TrainingSnapshot &snapshot, const std::vector<SignalRegion> &cameras, bool timing = false, bool greenHistory = false);
    constexpr double maxWaitThresholdSeconds = 60., maxWaitPenaltyWeight = 1.;
    double maxWaitPenaltyRate(double currentMaxStop);
    constexpr double adaptiveWaitScaleSeconds = 6.;
    enum class RewardProfile
    {
        Legacy,
        MaxWaitV1,
        MeanMaxWaitV2,
        SumMaxWaitV3
    };
    inline const char *rewardProfileName(RewardProfile profile) { return profile == RewardProfile::SumMaxWaitV3 ? "sum_max_wait_v3" : profile == RewardProfile::MeanMaxWaitV2 ? "mean_max_wait_v2"
                                                                                                                                  : profile == RewardProfile::MaxWaitV1       ? "max_wait_v1"
                                                                                                                                                                              : "legacy"; }
    std::array<VehicleProfile, vehicleKindCount> trainingSpeedProfiles(const std::array<VehicleProfile, vehicleKindCount> &base, double factor);
    void configureTrainingCameras(std::vector<TrafficLight> &lights, std::vector<SignalRegion> &regions, const QueueConfig &queue, bool classification = true);
    struct TrainingOptions
    {
        bool practical = false; // Explicit legacy API compatibility; app/runner default to practical.
        double tg = 5, minGreen = 5, decisionInterval = 1, switchPenalty = 0;
        std::string sessionId;
        GroupOrder groupOrder = GroupOrder::Free;
        std::vector<SignalRegion> cameras; // Schema 6/7: stable signal-ID order; optional class ages.
        TrainingEpisodeSettings episodes;
        TrainingEpisodeChoice episode;
        std::uint32_t episodeBaseSeed = 42;
        bool cameraTiming = false; // Schema 7 adds one queue-state age per camera.
        bool greenHistory = false; // Schema 8: green history + built-in excessive-wait reward.
        std::optional<StuckVehicleSettings> vehicleRemoval;
        RewardProfile rewardProfile = RewardProfile::MeanMaxWaitV2;
        bool lateSelection = false;
    };
    class SignalWaitTracker
    {
    public:
        void reset();
        void update(const std::vector<TrafficLight> &lights, const std::vector<Entity> &vehicles, const std::vector<SignalRegion> &regions, double now, const QueueConfig &config = {});
        const TrainingSnapshot &snapshot() const { return snapshot_; }
        std::vector<WaitEpisode> takeCompleted();
        std::vector<QueueChange> takeQueueChanges();
        void finish(double now, const std::string &outcome = "episode_end");

    private:
        struct Pending
        {
            WaitEpisode episode;
            bool stopped = false;
        };
        struct Clock
        {
            int phase = -1;
            double changed = 0, redSince = 0;
        };
        std::map<std::uint64_t, Pending> pending_;
        std::map<std::uint64_t, Clock> clocks_;
        struct QueueClock
        {
            int category = 0;
            double changed = 0;
        };
        std::map<std::uint64_t, QueueClock> queueClocks_;
        std::vector<QueueChange> queueChanges_;
        std::vector<WaitEpisode> completed_;
        TrainingSnapshot snapshot_;
        double previousTime_ = 0, totalWait_ = 0;
        bool initialized_ = false;
        std::vector<double> waitByGroup_ = std::vector<double>(2);
        std::uint64_t nextEpisode_ = 1;
        std::map<std::uint64_t, std::set<std::uint64_t>> visible_;
        std::map<std::uint64_t, std::deque<double>> entries_;
        std::vector<std::set<std::uint64_t>> groupVisible_;
        std::vector<std::deque<double>> groupEntries_;
        std::vector<double> observedDelayByGroup_;
        struct GreenClock
        {
            int phase = -1;
            double last = -1;
        };
        std::vector<GreenClock> greenClocks_;
        std::vector<std::pair<std::uint64_t, int>> groupLayout_;
        double clockOrigin_ = 0, maxWaitPenalty_ = 0, previousMaxStop_ = 0;
        double meanWaitPenalty_ = 0, maxStopPenalty_ = 0, previousMeanStop_ = 0;
    };
    // Hold a green indefinitely until requested otherwise or a red deadline wins.
    // maxRed=0 disables automatic deadline switching. Otherwise a forced switch finishes yellow, then holds all red
    // for the full Tr clearance period before the waiting group receives green.
    class HoldSignalController
    {
    public:
        void begin(std::vector<TrafficLight> &lights, const std::vector<SignalRegion> &regions, double now, double maxRed = 60, double tr = 8, double yellow = 3, double minGreen = 5, double tg = 5, GroupOrder order = GroupOrder::Free, bool lateSelection = false);
        bool update(std::vector<TrafficLight> &lights, double now);
        void request(int group); // -1 = hold; otherwise request an occupied group.
        const std::vector<int> &groups() const { return groups_; }
        void stop(std::vector<TrafficLight> &lights);
        bool active() const { return active_; }
        int greenGroup() const { return (stage_ == 0 || stage_ == 4) ? current_ : -1; }
        bool forced() const { return forced_ || forcedThisUpdate_; }
        bool selectingGreen() const { return active_ && stage_ == 5; }
        double countdown(int group, double now) const;
        double greenCountdown(int group, double now) const;
        bool decisionReady(double now) const;
        void annotate(TrainingSnapshot &snapshot, bool practical = false, bool classification = false) const;

    private:
        std::vector<TrafficLight> original_;
        std::vector<SignalRegion> regions_;
        double maxRed_ = 60, tr_ = 8, yellow_ = 3, minGreen_ = 5, tg_ = 5, stageStart_ = 0, greenStart_ = 0, lastNow_ = 0;
        std::uint64_t switches_ = 0;
        std::vector<double> redSince_, deadline_;
        std::vector<int> groups_;
        int stage_ = 2, current_ = 0, target_ = 0, requested_ = -1;
        bool active_ = false, forced_ = false;
        bool lateSelection_ = false, forcedThisUpdate_ = false;
        GroupOrder order_ = GroupOrder::Free;
        int nextGroup() const;
        void paint(std::vector<TrafficLight> &lights, double now);
        void releaseGreen(double now);
        int expiredGroup(double now) const;
    };
    struct DemandConfig
    {
        std::uint32_t seed = 42;
        double minimum = .02, maximum = 1.5, changeMin = 10, changeMax = 40, zeroProbability = .15;
    };
    struct DemandSource
    {
        int node = 0;
        double originalRate = 0, rate = 0, nextChange = 0, nextArrival = 0;
        std::uint64_t pendingArrivals = 0;
    };
    struct DemandEvent
    {
        double time = 0, rate = 0;
        int node = 0;
    };
    class RandomDemand
    {
    public:
        void begin(std::vector<DemandSource> sources, const DemandConfig &config, double now = 0);
        void update(double now);
        bool due(int node, double now);
        const std::vector<DemandSource> &sources() const { return sources_; }
        std::vector<DemandEvent> takeEvents();
        bool active() const { return active_; }
        void stop()
        {
            active_ = false;
            sources_.clear();
            events_.clear();
        }

    private:
        std::vector<DemandSource> sources_;
        std::vector<DemandEvent> events_;
        DemandConfig config_;
        std::mt19937 random_;
        bool active_ = false;
        double arrival(double now, double rate);
        void draw(DemandSource &source, double now);
    };
    struct RewardSegment
    {
        double offset = 0, duration = 0, cost = 0;
    };
    class TrainingRecorder
    {
    public:
        void open(const std::string &directory, std::uint32_t seed, const QueueConfig &queue, const DemandConfig &demand, double maxRed, double tr, double yellow, double clearance, int groupCount = 2, const TrainingOptions &options = {});
        void sample(const TrainingSnapshot &snapshot);
        void waits(const std::vector<WaitEpisode> &episodes);
        void queueChanges(const std::vector<QueueChange> &events);
        void demand(const std::vector<DemandEvent> &events);
        void spawn(double now, int node, double rate, bool inserted);
        void transition(const TrainingSnapshot &state, int requested, const TrainingSnapshot &next, bool done, bool forced, std::vector<int> agentActions = {});
        void close();
        bool active() const { return groups_.is_open(); }
        const std::string &directory() const { return directory_; }
        double reward(const TrainingSnapshot &state, const TrainingSnapshot &next) const;
        std::vector<double> rewards(const TrainingSnapshot &state, const TrainingSnapshot &next) const;
        void accrue(const TrainingSnapshot &snapshot);
        const std::vector<RewardSegment> &lastRewardTrace() const { return lastRewardTrace_; }

    private:
        std::string directory_, sessionId_;
        std::ofstream groups_, lights_, waits_, rates_, spawns_, transitions_, queueChanges_;
        std::uint32_t seed_ = 0;
        int groupCount_ = 2;
        TrainingOptions options_;
        bool maxRedEnabled_ = true;
        bool rewardClockInitialized_ = false;
        double rewardClock_ = 0, rewardCost_ = 0;
        std::uint64_t rewardSwitches_ = 0;
        std::vector<RewardSegment> rewardTrace_, lastRewardTrace_;
    };
}
