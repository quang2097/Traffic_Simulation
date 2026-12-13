#include "traffic/TrainingEpisodes.hpp"
#include <cmath>
#include <limits>
#include <stdexcept>

namespace traffic
{
    void TrainingEpisodeSettings::validate() const
    {
        if (!std::isfinite(duration) || duration < .1 || duration > 86400 || minimumVehicles < 1 || maximumVehicles > 10000 || minimumVehicles > maximumVehicles)
            throw std::invalid_argument("Training episodes need 0.1-86400 seconds and vehicle limits 1-10000 with minimum <= maximum");
        if (!std::isfinite(minimumSpeedFactor) || !std::isfinite(maximumSpeedFactor) || minimumSpeedFactor < .1 || maximumSpeedFactor > 5 || minimumSpeedFactor > maximumSpeedFactor)
            throw std::invalid_argument("Speed factors require 0.1 <= minimum <= maximum <= 5");
    }
    void TrainingEpisodeSequence::begin(const TrainingEpisodeSettings &settings, std::uint32_t baseSeed, int fixedLimit)
    {
        settings.validate();
        if (fixedLimit < 1 || fixedLimit > 10000)
            throw std::invalid_argument("Maximum vehicles must be 1-10000");
        settings_ = settings;
        baseSeed_ = baseSeed;
        fixedLimit_ = fixedLimit;
        index_ = 0;
        random_.seed(baseSeed ^ 0x6d2b79f5u);
        usedSeeds_ = {baseSeed};
    }
    TrainingEpisodeChoice TrainingEpisodeSequence::next()
    {
        if (!fixedLimit_)
            throw std::logic_error("Start the training episode sequence first");
        const int limit = settings_.randomizeVehicleLimit ? std::uniform_int_distribution<int>(settings_.minimumVehicles, settings_.maximumVehicles)(random_) : fixedLimit_;
        auto seed = baseSeed_;
        if (settings_.randomizeSeed)
        {
            do
            {
                seed = static_cast<std::uint32_t>(std::uniform_int_distribution<int>(0, std::numeric_limits<int>::max())(random_));
            } while (usedSeeds_.count(seed));
            usedSeeds_.insert(seed);
        }
        const double factor = settings_.randomizeSpeedFactor ? std::uniform_real_distribution<double>(settings_.minimumSpeedFactor, settings_.maximumSpeedFactor)(random_) : 1.;
        return {limit, seed, ++index_, factor};
    }
}
