#pragma once
#include <cstdint>
#include <random>
#include <string>
#include <utility>
#include <vector>

namespace traffic
{
    enum class TestController
    {
        Fixed,
        RL,
        Paired
    };
    enum class TestStop
    {
        Time,
        Completed,
        Either
    };
    struct SimulationTestConfig
    {
        TestController controller = TestController::Fixed;
        TestStop stop = TestStop::Time;
        int seed = 42, repeats = 1, maximumVehicles = 100;
        bool incrementSeed = true;
        double duration = 600, peakMinimum = .2, peakMaximum = 1.5, rateInterval = 20;
        std::uint64_t completedTarget = 100;
        void validate() const;
        bool timeLimited() const { return stop != TestStop::Completed; }
        std::string stopReason(double seconds, std::uint64_t completed) const;
        double step(double now, double requested) const;
    };
    struct SimulationTestTrial
    {
        TestController controller = TestController::Fixed;
        int seed = 42, repetition = 0;
    };
    std::vector<SimulationTestTrial> simulationTestPlan(const SimulationTestConfig &config);
    struct TestDemandSource
    {
        int node = 0;
        double originalRate = 0, weight = 0, rate = 0, nextArrival = 0;
        std::uint64_t pending = 0, offered = 0;
        std::mt19937 random;
    };
    // One random peak for every node: rate_i = peak * authored_i / max(authored).
    // Rate and node-arrival streams never depend on insertion success or controller.
    class ProportionalTestDemand
    {
    public:
        void begin(const std::vector<std::pair<int, double>> &nodes, const SimulationTestConfig &config, int seed);
        void update(double now);
        bool due(int node);
        void stop() { active_ = false; }
        bool active() const { return active_; }
        double peak() const { return peak_; }
        const std::vector<TestDemandSource> &sources() const { return sources_; }
        std::uint64_t offered() const;

    private:
        std::vector<TestDemandSource> sources_;
        std::mt19937 rateRandom_;
        double low_ = 0, high_ = 0, interval_ = 20, peak_ = 0, nextChange_ = 0, lastTime_ = 0;
        bool active_ = false;
        void draw(double now);
        void arrivals(double until);
    };
}
