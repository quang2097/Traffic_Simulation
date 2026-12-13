#pragma once
#include <cstdint>
#include <random>
#include <set>

namespace traffic
{
    struct TrainingEpisodeSettings
    {
        bool automaticReset = false, randomizeVehicleLimit = false, randomizeSeed = false;
        double duration = 600;
        int minimumVehicles = 50, maximumVehicles = 500;
        bool randomizeSpeedFactor = false;
        double minimumSpeedFactor = .8, maximumSpeedFactor = 1.2;
        void validate() const;
    };
    struct TrainingEpisodeChoice
    {
        int maximumVehicles = 0;
        std::uint32_t seed = 0;
        std::uint64_t index = 0;
        double speedFactor = 1;
    };
    class TrainingEpisodeSequence
    {
    public:
        void begin(const TrainingEpisodeSettings &settings, std::uint32_t baseSeed, int fixedLimit);
        TrainingEpisodeChoice next();

    private:
        TrainingEpisodeSettings settings_;
        std::mt19937 random_;
        std::set<std::uint32_t> usedSeeds_;
        std::uint32_t baseSeed_ = 0;
        std::uint64_t index_ = 0;
        int fixedLimit_ = 0;
    };
}
