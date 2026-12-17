#include "traffic/SimulationTesting.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>

namespace traffic
{
    void SimulationTestConfig::validate() const
    {
        if (seed < 0 || repeats < 1 || repeats > 1000 || maximumVehicles < 1 || maximumVehicles > 10000 ||
            !std::isfinite(duration) || duration <= 0 || duration > 1e7 || completedTarget < 1 ||
            !std::isfinite(peakMinimum) || !std::isfinite(peakMaximum) || peakMinimum < 0 || peakMaximum < peakMinimum || peakMaximum > 100 ||
            !std::isfinite(rateInterval) || rateInterval < .1 || rateInterval > 3600 ||
            (incrementSeed && seed > std::numeric_limits<int>::max() - (repeats - 1)))
            throw std::invalid_argument("Invalid test limits, seed, repeats, vehicle cap or random demand settings");
    }
    std::string SimulationTestConfig::stopReason(double seconds, std::uint64_t completed) const
    {
        if (stop != TestStop::Time && completed >= completedTarget)
            return "Completed vehicle target";
        if (timeLimited() && seconds + 1e-9 >= duration)
            return "Time limit";
        return {};
    }
    double SimulationTestConfig::step(double now, double requested) const
    {
        return timeLimited() ? std::max(0., std::min(requested, duration - now)) : requested;
    }
    std::vector<SimulationTestTrial> simulationTestPlan(const SimulationTestConfig &config)
    {
        config.validate();
        std::vector<SimulationTestTrial> plan;
        for (int repetition = 0; repetition < config.repeats; ++repetition)
        {
            int seed = config.seed + (config.incrementSeed ? repetition : 0);
            if (config.controller != TestController::RL)
                plan.push_back({TestController::Fixed, seed, repetition});
            if (config.controller != TestController::Fixed)
                plan.push_back({TestController::RL, seed, repetition});
        }
        return plan;
    }
    void ProportionalTestDemand::begin(const std::vector<std::pair<int, double>> &nodes, const SimulationTestConfig &config, int seed)
    {
        config.validate();
        std::set<int> identities;
        double maximum = 0;
        for (const auto &[node, rate] : nodes)
        {
            if (node < 0 || !identities.insert(node).second || !std::isfinite(rate) || rate < 0)
                throw std::invalid_argument("Invalid authored spawn-node rates");
            maximum = std::max(maximum, rate);
        }
        if (maximum <= 0 || nodes.empty())
            throw std::invalid_argument("Set a positive rate on at least one spawn node");
        if (config.stop == TestStop::Completed && config.peakMaximum == 0)
            throw std::invalid_argument("A completed-vehicle test needs positive demand");
        sources_.clear();
        low_ = config.peakMinimum;
        high_ = config.peakMaximum;
        interval_ = config.rateInterval;
        lastTime_ = 0;
        rateRandom_.seed(static_cast<std::uint32_t>(seed) ^ 0x63bd24a1u);
        for (const auto &[node, rate] : nodes)
        {
            TestDemandSource source;
            source.node = node;
            source.originalRate = rate;
            source.weight = rate / maximum;
            std::seed_seq sequence{static_cast<std::uint32_t>(seed), static_cast<std::uint32_t>(node), 0xf19a36c2u};
            source.random.seed(sequence);
            sources_.push_back(std::move(source));
        }
        std::sort(sources_.begin(), sources_.end(), [](const auto &a, const auto &b)
                  { return a.node < b.node; });
        active_ = true;
        draw(0);
    }
    void ProportionalTestDemand::draw(double now)
    {
        peak_ = low_ == high_ ? low_ : std::uniform_real_distribution<double>(low_, high_)(rateRandom_);
        nextChange_ = now + interval_;
        for (auto &source : sources_)
        {
            source.rate = peak_ * source.weight;
            source.nextArrival = source.rate > 0 ? now + std::exponential_distribution<double>(source.rate)(source.random) : std::numeric_limits<double>::infinity();
        }
    }
    void ProportionalTestDemand::arrivals(double until)
    {
        for (auto &source : sources_)
            while (source.nextArrival <= until + 1e-9)
            {
                ++source.pending;
                ++source.offered;
                source.nextArrival += std::exponential_distribution<double>(source.rate)(source.random);
            }
    }
    void ProportionalTestDemand::update(double now)
    {
        if (!std::isfinite(now) || now + 1e-9 < lastTime_)
            throw std::invalid_argument("Test demand clock moved backwards");
        if (!active_)
            return;
        while (nextChange_ <= now + 1e-9)
        {
            arrivals(nextChange_);
            draw(nextChange_);
        }
        arrivals(now);
        lastTime_ = now;
    }
    bool ProportionalTestDemand::due(int node)
    {
        auto source = std::find_if(sources_.begin(), sources_.end(), [&](const auto &s)
                                   { return s.node == node; });
        if (!active_ || source == sources_.end() || !source->pending)
            return false;
        --source->pending;
        return true;
    }
    std::uint64_t ProportionalTestDemand::offered() const
    {
        std::uint64_t total = 0;
        for (const auto &source : sources_)
            total += source.offered;
        return total;
    }
}
