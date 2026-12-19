#include "traffic/TrainingData.hpp"
#include "traffic/Geometry.hpp"
#include <algorithm>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <set>
#include <sstream>
#include <stdexcept>

namespace traffic
{
    namespace
    {
        double dot(Vec2 a, Vec2 b) { return a.x * b.x + a.y * b.y; }
        WaitSummary summarize(std::vector<double> values)
        {
            WaitSummary result;
            result.count = static_cast<int>(values.size());
            if (values.empty())
                return result;
            std::sort(values.begin(), values.end());
            result.minimum = values.front();
            result.maximum = values.back();
            result.median = (values[(values.size() - 1) / 2] + values[values.size() / 2]) * .5;
            for (double value : values)
                result.mean += value;
            result.mean /= values.size();
            return result;
        }
        int code(LightPhase phase) { return phase == LightPhase::Red ? 0 : phase == LightPhase::Yellow ? 1
                                                                                                       : 2; }
        double offset(double phase, double now, double cycle)
        {
            double value = std::fmod(phase - now, cycle);
            return value < 0 ? value + cycle : value;
        }
        void row(std::ostream &out, double time, std::uint64_t id, const QueueFeatures &q) { out << time << ',' << id << ',' << q.category << ',' << queueCategoryName(q.category) << ',' << q.metres << ',' << q.vehicles << ',' << q.cameraLimit << ',' << q.phase << ',' << q.phaseAge << ',' << q.redAge << ',' << q.countdown << ',' << q.wait.count << ',' << q.wait.minimum << ',' << q.wait.maximum << ',' << q.wait.median << ',' << q.wait.mean << ',' << q.density << ',' << q.tgCountdown << ',' << q.visibleVehicles << ',' << q.flowRate << ',' << q.queueAge << ',' << q.queueChanged << ',' << q.sinceGreen << ',' << q.lastGreenAt << '\n'; }
        void array(std::ostream &out, const TrainingSnapshot &snapshot, bool practical = false, const std::vector<SignalRegion> &cameras = {}, bool timing = false, bool greenHistory = false)
        {
            auto values = !cameras.empty() ? cameraClassificationFeatures(snapshot, cameras, timing, greenHistory) : practical ? classificationFeatures(snapshot, greenHistory)
                                                                                                                               : trainingFeatures(snapshot);
            out << '[';
            for (std::size_t i = 0; i < values.size(); ++i)
            {
                if (i)
                    out << ',';
                out << values[i];
            }
            out << ']';
        }
    }
    const char *queueCategoryName(int category)
    {
        static const char *names[]{"none", "short", "moderate", "long"};
        return names[std::clamp(category, 0, 3)];
    }
    std::array<VehicleProfile, vehicleKindCount> trainingSpeedProfiles(const std::array<VehicleProfile, vehicleKindCount> &base, double factor)
    {
        if (!std::isfinite(factor) || factor <= 0)
            throw std::invalid_argument("Speed factor must be positive and finite");
        auto profiles = base;
        for (auto &p : profiles)
        {
            p.motion.speedMean *= factor;
            p.motion.speedStdDev *= factor;
            if (!std::isfinite(p.motion.speedMean) || !std::isfinite(p.motion.speedStdDev) || p.motion.speedMean < .05 || p.motion.speedMean > 50 || p.motion.speedStdDev < 0 || p.motion.speedStdDev > 50)
                throw std::invalid_argument("Scaled speed means must stay in 0.05-50 m/s and standard deviations in 0-50 m/s");
        }
        return profiles;
    }
    std::vector<double> trainingFeatures(const TrainingSnapshot &snapshot)
    {
        std::vector<double> result(trainingFeatureCount * snapshot.groups.size());
        for (std::size_t group = 0; group < snapshot.groups.size(); ++group)
        {
            const auto &q = snapshot.groups[group];
            std::array<double, trainingFeatureCount> values{static_cast<double>(q.category), q.metres, static_cast<double>(q.vehicles), q.cameraLimit ? 1. : 0., static_cast<double>(q.phase), q.phaseAge, q.redAge, q.countdown, static_cast<double>(q.wait.count), q.wait.minimum, q.wait.maximum, q.wait.median, q.wait.mean, q.density};
            std::copy(values.begin(), values.end(), result.begin() + group * trainingFeatureCount);
        }
        return result;
    }
    std::vector<double> practicalFeatures(const TrainingSnapshot &snapshot)
    {
        std::vector<double> result;
        result.reserve(practicalFeatureCount * snapshot.groups.size());
        for (const auto &q : snapshot.groups)
            result.insert(result.end(), {q.metres, static_cast<double>(q.visibleVehicles), q.density, static_cast<double>(q.phase), q.phaseAge, q.countdown, q.tgCountdown, q.flowRate});
        return result;
    }
    std::vector<double> classificationFeatures(const TrainingSnapshot &snapshot, bool greenHistory)
    {
        std::vector<double> result;
        result.reserve((classificationFeatureCount + (greenHistory ? 1 : 0)) * snapshot.groups.size());
        for (const auto &q : snapshot.groups)
        {
            result.insert(result.end(), {static_cast<double>(q.category), static_cast<double>(q.phase), q.phaseAge, q.countdown, q.tgCountdown});
            if (greenHistory)
                result.push_back(q.sinceGreen);
        }
        return result;
    }
    std::vector<double> cameraClassificationFeatures(const TrainingSnapshot &snapshot, const std::vector<SignalRegion> &cameras, bool timing, bool greenHistory)
    {
        std::vector<double> result;
        result.reserve(cameras.size() * (timing ? 2 : 1) + (greenHistory ? 5 : 4) * snapshot.groups.size());
        for (const auto &camera : cameras)
        {
            auto found = snapshot.lights.find(camera.lightId);
            if (found == snapshot.lights.end())
                throw std::invalid_argument("A configured camera is missing from the observation");
            result.push_back(found->second.category);
        }
        if (timing)
            for (const auto &camera : cameras)
                result.push_back(snapshot.lights.at(camera.lightId).queueAge);
        for (const auto &q : snapshot.groups)
        {
            result.insert(result.end(), {static_cast<double>(q.phase), q.phaseAge, q.countdown, q.tgCountdown});
            if (greenHistory)
                result.push_back(q.sinceGreen);
        }
        return result;
    }
    void configureTrainingCameras(std::vector<TrafficLight> &lights, std::vector<SignalRegion> &regions, const QueueConfig &queue, bool classification)
    {
        if (!std::isfinite(queue.horizon) || queue.horizon <= 0 || queue.horizon > 2000 || !std::isfinite(queue.shortLimit) || !std::isfinite(queue.moderateLimit) || queue.shortLimit < 0 || queue.moderateLimit <= queue.shortLimit || (classification && (queue.byCount || queue.shortLimit <= 0 || queue.moderateLimit >= queue.horizon)))
            throw std::invalid_argument("Use 0 < short limit < moderate limit < camera range for classification data");
        for (auto &light : lights)
        {
            light.cameraRangeMetres = queue.horizon;
            light.shortQueueMetres = queue.shortLimit;
            light.moderateQueueMetres = queue.moderateLimit;
        }
        for (auto &region : regions)
            region.depth = queue.horizon;
    }
    double maxWaitPenaltyRate(double wait)
    {
        const double excess = std::max(0., wait - maxWaitThresholdSeconds) / maxWaitThresholdSeconds;
        return maxWaitPenaltyWeight * excess * excess;
    }
    void SignalWaitTracker::reset()
    {
        greenClocks_.clear();
        groupLayout_.clear();
        clockOrigin_ = maxWaitPenalty_ = previousMaxStop_ = meanWaitPenalty_ = maxStopPenalty_ = previousMeanStop_ = 0;
        pending_.clear();
        clocks_.clear();
        queueClocks_.clear();
        queueChanges_.clear();
        completed_.clear();
        visible_.clear();
        entries_.clear();
        groupVisible_.clear();
        groupEntries_.clear();
        observedDelayByGroup_.clear();
        snapshot_ = {};
        previousTime_ = totalWait_ = 0;
        initialized_ = false;
        waitByGroup_.assign(2, 0);
        nextEpisode_ = 1;
    }
    std::vector<WaitEpisode> SignalWaitTracker::takeCompleted()
    {
        auto result = std::move(completed_);
        completed_.clear();
        return result;
    }
    std::vector<QueueChange> SignalWaitTracker::takeQueueChanges()
    {
        auto result = std::move(queueChanges_);
        queueChanges_.clear();
        return result;
    }
    void SignalWaitTracker::finish(double now, const std::string &outcome)
    {
        for (auto &[id, pending] : pending_)
        {
            pending.episode.end = now;
            pending.episode.outcome = outcome;
            completed_.push_back(pending.episode);
        }
        pending_.clear();
    }
    void SignalWaitTracker::update(const std::vector<TrafficLight> &lights, const std::vector<Entity> &vehicles, const std::vector<SignalRegion> &regions, double now, const QueueConfig &config)
    {
        if (!std::isfinite(now) || now < 0 || !std::isfinite(config.horizon) || config.horizon <= 0 || !std::isfinite(config.shortLimit) || !std::isfinite(config.moderateLimit) || config.shortLimit < 0 || config.moderateLimit <= config.shortLimit || !std::isfinite(config.stoppedSpeed) || config.stoppedSpeed < 0)
            throw std::invalid_argument("Invalid queue/camera configuration");
        std::vector<std::pair<std::uint64_t, int>> layout;
        for (const auto &region : regions)
            layout.emplace_back(region.lightId, region.group);
        std::sort(layout.begin(), layout.end());
        if (initialized_ && layout != groupLayout_)
            reset();
        int groupCount = signalGroupCount(regions);
        if (now < previousTime_ || (initialized_ && snapshot_.groups.size() != static_cast<std::size_t>(groupCount)))
            reset();
        double dt = initialized_ ? now - previousTime_ : 0;
        if (!initialized_)
            clockOrigin_ = now;
        groupLayout_ = layout;
        initialized_ = true;
        previousTime_ = now;
        snapshot_ = {};
        snapshot_.time = now;
        snapshot_.groups.resize(groupCount);
        waitByGroup_.resize(groupCount);
        auto findLight = [&](std::uint64_t id)
        { return std::find_if(lights.begin(), lights.end(), [&](const auto &light)
                              { return light.id == id; }); };
        for (const auto &light : lights)
            if (light.enabled)
            {
                int phase = code(light.phase(now));
                auto [it, inserted] = clocks_.emplace(light.id, Clock{phase, now, phase == 0 ? now : -1});
                auto &clock = it->second;
                if (clock.phase != phase)
                {
                    clock.changed = now;
                    if (phase == 0)
                        clock.redSince = now;
                    else
                        clock.redSince = -1;
                    clock.phase = phase;
                }
                auto &q = snapshot_.lights[light.id];
                q.phase = phase;
                q.phaseAge = now - clock.changed;
                q.redAge = clock.redSince < 0 ? 0 : now - clock.redSince;
            }
        std::map<std::uint64_t, const Entity *> present;
        for (const auto &vehicle : vehicles)
            present[vehicle.id] = &vehicle;
        for (auto it = pending_.begin(); it != pending_.end();)
        {
            auto light = findLight(it->second.episode.light);
            auto vehicle = present.find(it->first);
            std::string outcome;
            if (vehicle == present.end())
                outcome = "removed_before_crossing";
            else if (light == lights.end() || !light->enabled)
                outcome = "signal_removed";
            else
            {
                auto d = light->controlledDirection();
                Vec2 side{-d.y, d.x};
                auto body = corners(vehicle->second->footprint());
                double rear = 1e100, front = -1e100, lowSide = 1e100, highSide = -1e100;
                for (auto p : body)
                {
                    auto delta = p - (light->a + light->b) * .5;
                    rear = std::min(rear, dot(delta, d));
                    front = std::max(front, dot(delta, d));
                    lowSide = std::min(lowSide, dot(delta, side));
                    highSide = std::max(highSide, dot(delta, side));
                }
                auto region = std::find_if(regions.begin(), regions.end(), [&](auto &r)
                                           { return r.lightId == light->id; });
                double width = region != regions.end() && region->width > 0 ? region->width : length(light->b - light->a);
                if (front > 0)
                    outcome = "crossed";
                else if (front < -config.horizon || lowSide > width * .5 || highSide < -width * .5)
                    outcome = "left_camera";
            }
            if (!outcome.empty())
            {
                auto event = it->second.episode;
                event.end = now;
                event.outcome = outcome;
                completed_.push_back(event);
                it = pending_.erase(it);
            }
            else
                ++it;
        }
        for (const auto &vehicle : vehicles)
        {
            bool stopped = vehicle.speed <= config.stoppedSpeed;
            auto pending = pending_.find(vehicle.id);
            if (pending == pending_.end() && stopped)
            {
                double nearest = 1e100;
                const TrafficLight *selected = nullptr;
                int group = 0;
                Vec2 travel{std::cos(vehicle.heading), std::sin(vehicle.heading)};
                if (vehicle.reversing)
                    travel = travel * -1;
                for (const auto &region : regions)
                {
                    auto light = findLight(region.lightId);
                    if (light == lights.end() || !light->enabled || region.group < 0 || region.group >= groupCount || !light->controlsDirection(travel))
                        continue;
                    auto d = light->controlledDirection();
                    Vec2 side{-d.y, d.x}, delta = (light->a + light->b) * .5 - vehicle.center;
                    double ahead = dot(delta, d), width = region.width > 0 ? region.width : length(light->b - light->a);
                    if (ahead < vehicle.length * .5 || ahead > config.horizon + vehicle.length * .5 || std::abs(dot(delta, side)) > width * .5 + vehicle.width * .5)
                        continue;
                    bool residual = std::any_of(pending_.begin(), pending_.end(), [&](const auto &item)
                                                { return item.second.episode.light == light->id; });
                    if (light->phase(now) == LightPhase::Green && !residual)
                        continue;
                    if (ahead < nearest)
                    {
                        nearest = ahead;
                        selected = &*light;
                        group = region.group;
                    }
                }
                if (selected)
                {
                    WaitEpisode episode;
                    episode.episode = nextEpisode_++;
                    episode.vehicle = vehicle.id;
                    episode.light = selected->id;
                    episode.group = group;
                    episode.firstStop = now - dt;
                    pending = pending_.emplace(vehicle.id, Pending{episode, false}).first;
                }
            }
            if (pending != pending_.end())
            {
                if (stopped)
                {
                    pending->second.episode.wait += dt;
                    totalWait_ += dt;
                    waitByGroup_[pending->second.episode.group] += dt;
                    if (!pending->second.stopped)
                        ++pending->second.episode.bursts;
                }
                pending->second.stopped = stopped;
            }
        }
        std::map<std::uint64_t, std::vector<double>> lightWaits;
        std::vector<std::vector<double>> groupWaits(groupCount);
        for (const auto &[id, pending] : pending_)
        {
            auto found = present.find(id);
            auto light = findLight(pending.episode.light);
            if (found == present.end() || light == lights.end())
                continue;
            const auto &vehicle = *found->second;
            auto &q = snapshot_.lights[light->id];
            auto d = light->controlledDirection();
            double tail = 0;
            for (auto corner : corners(vehicle.footprint()))
                tail = std::max(tail, -dot(corner - (light->a + light->b) * .5, d));
            q.metres = std::max(q.metres, std::min(config.horizon, tail));
            q.cameraLimit = q.cameraLimit || tail >= config.horizon - .01;
            ++q.vehicles;
            lightWaits[light->id].push_back(pending.episode.wait);
            groupWaits[pending.episode.group].push_back(pending.episode.wait);
        }
        auto cameraRegions = regions;
        for (auto &region : cameraRegions)
            region.depth = config.horizon;
        auto densities = observeSignalGroups(lights, vehicles, cameraRegions);
        std::vector<bool> initialized(groupCount);
        for (const auto &region : regions)
        {
            auto found = snapshot_.lights.find(region.lightId);
            if (found == snapshot_.lights.end())
                continue;
            auto &q = found->second;
            q.wait = summarize(lightWaits[region.lightId]);
            double extent = config.byCount ? q.vehicles : q.metres;
            q.category = q.vehicles == 0 ? 0 : extent <= config.shortLimit  ? 1
                                           : extent <= config.moderateLimit ? 2
                                                                            : 3;
            auto density = std::find_if(densities.regions.begin(), densities.regions.end(), [&](auto &value)
                                        { return value.lightId == region.lightId; });
            if (density != densities.regions.end())
                q.density = density->density;
            if (region.group < 0 || region.group >= groupCount)
                continue;
            auto &group = snapshot_.groups[region.group];
            if (!initialized[region.group])
            {
                group.phase = q.phase;
                group.phaseAge = q.phaseAge;
                initialized[region.group] = true;
            }
            else
            {
                if (group.phase != q.phase)
                    group.phase = -1;
                group.phaseAge = std::min(group.phaseAge, q.phaseAge);
            }
            group.redAge = std::max(group.redAge, q.redAge);
            group.metres = std::max(group.metres, q.metres);
            group.vehicles += q.vehicles;
            group.cameraLimit = group.cameraLimit || q.cameraLimit;
        }
        // Local detections only: no vehicle wait histories enter practical inputs.
        // Deduplicate overlapping cameras within a group, including flow entries.
        std::vector<std::set<std::uint64_t>> visibleGroups(groupCount), stoppedGroups(groupCount);
        observedDelayByGroup_.resize(groupCount);
        groupVisible_.resize(groupCount);
        groupEntries_.resize(groupCount);
        for (const auto &region : densities.regions)
        {
            auto light = findLight(region.lightId);
            auto &q = snapshot_.lights[region.lightId];
            std::set<std::uint64_t> detected;
            for (const auto &vehicle : vehicles)
            {
                Vec2 direction{std::cos(vehicle.heading), std::sin(vehicle.heading)};
                if (vehicle.reversing)
                    direction = direction * -1;
                if (!light->controlsDirection(direction) || length(vehicle.center - (light->a + light->b) * .5) > config.horizon + vehicle.length + length(light->b - light->a))
                    continue;
                if (!geometry::violatesClearance(corners(vehicle.footprint()), region.polygon, 0))
                    continue;
                detected.insert(vehicle.id);
                visibleGroups[region.group].insert(vehicle.id);
                if (vehicle.speed <= config.stoppedSpeed)
                    stoppedGroups[region.group].insert(vehicle.id);
            }
            auto &events = entries_[region.lightId];
            for (auto id : detected)
                if (dt > 0 && !visible_[region.lightId].count(id))
                    events.push_back(now);
            while (!events.empty() && events.front() <= now - 15)
                events.pop_front();
            q.visibleVehicles = static_cast<int>(detected.size());
            q.flowRate = events.size() / 15.;
            visible_[region.lightId] = std::move(detected);
        }
        for (int group = 0; group < groupCount; ++group)
        {
            auto &q = snapshot_.groups[group];
            q.wait = summarize(groupWaits[group]);
            double extent = config.byCount ? q.vehicles : q.metres;
            q.category = q.vehicles == 0 ? 0 : extent <= config.shortLimit  ? 1
                                           : extent <= config.moderateLimit ? 2
                                                                            : 3;
            q.density = densities.density[group];
            q.visibleVehicles = static_cast<int>(visibleGroups[group].size());
            auto &events = groupEntries_[group];
            for (auto id : visibleGroups[group])
                if (dt > 0 && !groupVisible_[group].count(id))
                    events.push_back(now);
            while (!events.empty() && events.front() <= now - 15)
                events.pop_front();
            q.flowRate = events.size() / 15.;
            groupVisible_[group] = std::move(visibleGroups[group]);
            observedDelayByGroup_[group] += dt * stoppedGroups[group].size();
            snapshot_.observedDelay += observedDelayByGroup_[group];
        }
        std::set<std::uint64_t> active;
        for (const auto &region : regions)
        {
            auto found = snapshot_.lights.find(region.lightId);
            if (found == snapshot_.lights.end())
                continue;
            auto &q = found->second;
            active.insert(region.lightId);
            auto [it, inserted] = queueClocks_.emplace(region.lightId, QueueClock{q.category, now});
            auto &clock = it->second;
            if (!inserted && clock.category != q.category)
            {
                queueChanges_.push_back({region.lightId, region.group, clock.category, q.category, now, now - clock.changed});
                // This model input is class age, including a stable None class.
                // Occupied/empty duration is a different observation contract.
                clock = {q.category, now};
            }
            q.queueChanged = clock.changed;
            q.queueAge = now - clock.changed;
        }
        for (auto it = queueClocks_.begin(); it != queueClocks_.end();)
            if (!active.count(it->first))
                it = queueClocks_.erase(it);
            else
                ++it;
        greenClocks_.resize(groupCount);
        for (int group = 0; group < groupCount; ++group)
        {
            auto &q = snapshot_.groups[group];
            auto &clock = greenClocks_[group];
            if (q.phase == 2 && clock.phase != 2)
                clock.last = now;
            clock.phase = q.phase;
            q.lastGreenAt = clock.last;
            q.sinceGreen = std::max(0., now - (clock.last < 0 ? clockOrigin_ : clock.last));
        }
        for (const auto &region : regions)
        {
            auto found = snapshot_.lights.find(region.lightId);
            if (found != snapshot_.lights.end() && region.group >= 0 && region.group < groupCount)
            {
                const auto &q = snapshot_.groups[region.group];
                found->second.sinceGreen = q.sinceGreen;
                found->second.lastGreenAt = q.lastGreenAt;
            }
        }
        for (const auto &vehicle : vehicles)
        {
            snapshot_.currentMaxStop = std::max(snapshot_.currentMaxStop, vehicle.signalStopSeconds);
            snapshot_.currentMeanStop += vehicle.signalStopSeconds;
        }
        if (!vehicles.empty())
            snapshot_.currentMeanStop /= vehicles.size();
        const double maximum = snapshot_.currentMaxStop;
        if (dt > 0 && maximum > previousMaxStop_ && std::abs(maximum - previousMaxStop_ - dt) < 1e-6 * dt + 1e-10)
        {
            auto integral = [](double wait)
            {const double excess=std::max(0.,wait-maxWaitThresholdSeconds);return maxWaitPenaltyWeight*excess*excess*excess/(3*maxWaitThresholdSeconds*maxWaitThresholdSeconds); };
            maxWaitPenalty_ += integral(maximum) - integral(previousMaxStop_);
        }
        else
            maxWaitPenalty_ += dt * (maxWaitPenaltyRate(previousMaxStop_) + maxWaitPenaltyRate(maximum)) * .5;
        meanWaitPenalty_ += dt * (previousMeanStop_ + snapshot_.currentMeanStop) / (2 * adaptiveWaitScaleSeconds);
        maxStopPenalty_ += dt * (previousMaxStop_ * previousMaxStop_ + previousMaxStop_ * maximum + maximum * maximum) / (3 * adaptiveWaitScaleSeconds * adaptiveWaitScaleSeconds);
        previousMeanStop_ = snapshot_.currentMeanStop;
        previousMaxStop_ = maximum;
        snapshot_.maxWaitPenalty = maxWaitPenalty_;
        snapshot_.meanWaitPenalty = meanWaitPenalty_;
        snapshot_.maxStopPenalty = maxStopPenalty_;
        snapshot_.observedDelayByGroup = observedDelayByGroup_;
        snapshot_.totalWait = totalWait_;
        snapshot_.totalWaitByGroup = waitByGroup_;
    }
    void HoldSignalController::begin(std::vector<TrafficLight> &lights, const std::vector<SignalRegion> &regions, double now, double maxRed, double tr, double yellow, double minGreen, double tg, GroupOrder order, bool lateSelection)
    {
        if (order != GroupOrder::Free && order != GroupOrder::Fixed)
            throw std::invalid_argument("Unknown group order");
        if (active_ || !std::isfinite(now) || now < 0 || !std::isfinite(maxRed) || !std::isfinite(tr) || !std::isfinite(yellow) || !std::isfinite(minGreen) || !std::isfinite(tg) || tg < 0 || tg > 120 || minGreen < 0 || minGreen > 120 || maxRed < 0 || (maxRed > 0 && maxRed < tr + minGreen) || tr < .1 || yellow < .1 || maxRed > 3600 || tr > 120 || yellow > 30)
            throw std::invalid_argument("Use maximum red 0 to disable it, or allow Tr plus minimum green; use Tg 0-120 s and positive Tr/yellow");
        if (lights.empty())
            throw std::invalid_argument("Assign at least one light to a training group");
        int groupCount = signalGroupCount(regions);
        std::vector<bool> groups(groupCount);
        for (const auto &light : lights)
        {
            auto region = std::find_if(regions.begin(), regions.end(), [&](auto &value)
                                       { return value.lightId == light.id; });
            if (!light.enabled || region == regions.end() || region->group < 0 || region->group >= groupCount)
                throw std::invalid_argument("Enable and assign every signal to a group");
            groups[region->group] = true;
        }
        groups_.clear();
        for (int g = 0; g < groupCount; ++g)
            if (groups[g])
                groups_.push_back(g);
        lateSelection_ = lateSelection;
        forcedThisUpdate_ = false;
        order_ = order;
        original_ = lights;
        regions_ = regions;
        maxRed_ = maxRed;
        tr_ = tr;
        yellow_ = yellow;
        minGreen_ = minGreen;
        tg_ = tg;
        switches_ = 0;
        stage_ = 3;
        current_ = target_ = groups_.front();
        requested_ = -1;
        stageStart_ = greenStart_ = lastNow_ = now;
        redSince_.assign(groupCount, now + yellow);
        deadline_.assign(groupCount, -1);
        active_ = true;
        forced_ = false;
        paint(lights, now);
    }
    int HoldSignalController::nextGroup() const
    {
        auto current = std::find(groups_.begin(), groups_.end(), current_);
        return current == groups_.end() || ++current == groups_.end() ? groups_.front() : *current;
    }
    void HoldSignalController::request(int group)
    {
        if (group < -1 || (group >= 0 && std::find(groups_.begin(), groups_.end(), group) == groups_.end()))
            throw std::invalid_argument("Request an occupied group, or -1 to hold");
        if (stage_ == 5)
        {
            requested_ = group;
            return;
        }
        if (stage_ == 0)
            requested_ = (order_ == GroupOrder::Fixed && group >= 0 && group != nextGroup()) ? -1 : group;
    }
    double HoldSignalController::countdown(int group, double now) const { return active_ && (stage_ == 2 || stage_ == 5) && group == target_ ? (stage_ == 5 ? 0. : std::max(lateSelection_ ? 1e-6 : 0., stageStart_ + tr_ - now)) : -1; }
    double HoldSignalController::greenCountdown(int group, double now) const { return active_ && stage_ == 4 && group == current_ ? std::max(0., stageStart_ + tg_ - now) : -1; }
    bool HoldSignalController::decisionReady(double now) const
    {
        if (active_ && stage_ == 5)
            return true;
        if (!active_ || stage_ != 0 || now + 1e-9 < greenStart_ + minGreen_)
            return false;
        if (maxRed_ > 0)
            for (int group : groups_)
                if (group != current_ && redSince_[group] >= 0 && now - redSince_[group] + 1e-9 >= maxRed_)
                    return false;
        return true;
    }
    void HoldSignalController::annotate(TrainingSnapshot &state, bool practical, bool classification) const
    {
        const int count = static_cast<int>(state.groups.size());
        state.actionMask.assign(count + 1, 0);
        state.actionMask.back() = 1;
        state.decisionReady = decisionReady(state.time);
        state.selectingGreen = selectingGreen();
        state.switches = switches_;
        for (int g = 0; g < count; ++g)
        {
            auto &q = state.groups[g];
            q.countdown = countdown(g, state.time);
            q.tgCountdown = greenCountdown(g, state.time);
            if (practical && active_)
            {
                if (q.phase == 2 && g == current_)
                    q.phaseAge = std::max(0., state.time - greenStart_);
                else if (q.phase == 1)
                    q.phaseAge = std::max(0., state.time - stageStart_);
                else if (q.phase == 0 && redSince_[g] >= 0)
                    q.phaseAge = std::max(0., state.time - redSince_[g]);
                q.redAge = q.phase == 0 ? q.phaseAge : 0;
            }
            const bool voluntary = classification ? (q.phase == 0 && q.category > 0) : (!practical || q.visibleVehicles > 0 || q.metres > 0);
            if (state.decisionReady && g != current_ && (order_ == GroupOrder::Free || g == nextGroup()) && std::find(groups_.begin(), groups_.end(), g) != groups_.end() && voluntary)
                state.actionMask[g] = 1;
        }
        if (state.selectingGreen)
        {
            std::fill(state.actionMask.begin(), state.actionMask.end(), 0);
            bool demand = false;
            for (int g : groups_)
                if (state.groups[g].phase == 0 && state.groups[g].category > 0)
                {
                    state.actionMask[g] = 1;
                    demand = true;
                }
            // Clearance is complete: resume a green even if all demand disappeared.
            if (!demand)
                state.actionMask[target_] = 1;
        }
        for (auto &[id, q] : state.lights)
        {
            auto r = std::find_if(regions_.begin(), regions_.end(), [&](const auto &r)
                                  { return r.lightId == id; });
            if (r != regions_.end())
            {
                q.countdown = countdown(r->group, state.time);
                q.tgCountdown = greenCountdown(r->group, state.time);
                if (practical && q.phase == state.groups[r->group].phase)
                {
                    q.phaseAge = state.groups[r->group].phaseAge;
                    q.redAge = state.groups[r->group].redAge;
                }
            }
        }
    }
    void HoldSignalController::paint(std::vector<TrafficLight> &lights, double now)
    {
        for (auto &light : lights)
        {
            auto region = std::find_if(regions_.begin(), regions_.end(), [&](const auto &r)
                                       { return r.lightId == light.id; });
            if (region == regions_.end())
                throw std::invalid_argument("Signal layout changed during hold control");
            int group = region->group;
            auto original = std::find_if(original_.begin(), original_.end(), [&](const auto &l)
                                         { return l.id == light.id; });
            bool green = (stage_ == 0 || stage_ == 4) && group == current_, yellow = (stage_ == 1 && group == current_) || (stage_ == 3 && original->phase(stageStart_) != LightPhase::Red);
            light.externallyControlled = true;
            light.externalPhase = green ? LightPhase::Green : yellow ? LightPhase::Yellow
                                                                     : LightPhase::Red;
        }
    }
    void HoldSignalController::releaseGreen(double now)
    {
        forcedThisUpdate_ = forcedThisUpdate_ || forced_;
        stage_ = 0;
        current_ = target_;
        greenStart_ = now;
        redSince_[current_] = -1;
        deadline_[current_] = -1;
        requested_ = -1;
        forced_ = false;
    }
    int HoldSignalController::expiredGroup(double now) const
    {
        int oldest = -1;
        if (maxRed_ <= 0)
            return oldest;
        for (int g : groups_)
            if (redSince_[g] >= 0 && now - redSince_[g] + 1e-9 >= maxRed_ && (oldest < 0 || redSince_[g] < redSince_[oldest]))
                oldest = g;
        return oldest;
    }
    bool HoldSignalController::update(std::vector<TrafficLight> &lights, double now)
    {
        forcedThisUpdate_ = false;
        if (!active_)
            return false;
        if (now < lastNow_ || !std::isfinite(now))
            throw std::invalid_argument("Hold controller clock moved backwards");
        lastNow_ = now;
        if (lights.size() != original_.size())
            throw std::invalid_argument("Signal layout changed during hold control");
        for (const auto &light : lights)
            if (std::none_of(original_.begin(), original_.end(), [&](const auto &old)
                             { return light.id == old.id && light.enabled == old.enabled && length(light.a - old.a) + length(light.b - old.b) < 1e-8 && length(light.controlledDirection() - old.controlledDirection()) < 1e-8; }))
                throw std::invalid_argument("Signal geometry changed during hold control");
        bool changed = false;
        if (stage_ == 4 && now + 1e-9 >= stageStart_ + tg_)
        {
            stage_ = 1;
            stageStart_ = now;
            changed = true;
        }
        // Start Tr when the engine actually changes to all-red. A step crossing a
        // boundary may lengthen yellow/clearance, but must never shorten Tr.
        if ((stage_ == 1 || stage_ == 3) && now + 1e-9 >= stageStart_ + yellow_)
        {
            stageStart_ = now;
            if (stage_ == 1)
                redSince_[current_] = now;
            else
                std::fill(redSince_.begin(), redSince_.end(), now);
            stage_ = 2;
            changed = true;
        }
        if (stage_ == 2 && now + 1e-9 >= stageStart_ + tr_)
        {
            int expired = expiredGroup(now);
            if (lateSelection_ && order_ == GroupOrder::Free && !forced_ && expired < 0)
            {
                stage_ = 5;
                requested_ = -1;
            }
            else
            {
                if (lateSelection_ && order_ == GroupOrder::Free && !forced_ && expired >= 0)
                {
                    target_ = expired;
                    forced_ = true;
                }
                releaseGreen(now);
            }
            changed = true;
        }
        if (stage_ == 5)
        {
            int expired = expiredGroup(now);
            if (expired >= 0)
            {
                target_ = expired;
                forced_ = true;
                releaseGreen(now);
                changed = true;
            }
            else if (requested_ >= 0)
            {
                target_ = requested_;
                releaseGreen(now);
                changed = true;
            }
        }
        if (stage_ == 0 && (!changed || !lateSelection_))
        {
            int oldest = -1;
            for (int g : groups_)
                if (g != current_)
                {
                    if (redSince_[g] < 0)
                        redSince_[g] = greenStart_;
                    if (oldest < 0 || redSince_[g] < redSince_[oldest])
                        oldest = g;
                }
            bool expired = maxRed_ > 0 && oldest >= 0 && now - redSince_[oldest] + 1e-9 >= maxRed_;
            bool request = requested_ >= 0 && requested_ != current_ && now - greenStart_ + 1e-9 >= minGreen_;
            if ((expired || request) && now - greenStart_ + 1e-9 >= minGreen_)
            {
                target_ = order_ == GroupOrder::Fixed ? nextGroup() : expired ? oldest
                                                                              : requested_;
                stage_ = tg_ > 0 ? 4 : 1;
                stageStart_ = now;
                forced_ = expired;
                requested_ = -1;
                ++switches_;
                changed = true;
            }
        }
        // Re-anchor constant held phases; no automatic fixed-cycle release is allowed.
        paint(lights, now);
        return changed;
    }
    void HoldSignalController::stop(std::vector<TrafficLight> &lights)
    {
        if (active_)
            for (auto &light : lights)
            {
                auto found = std::find_if(original_.begin(), original_.end(), [&](auto &old)
                                          { return old.id == light.id; });
                if (found != original_.end())
                {
                    light.greenSeconds = found->greenSeconds;
                    light.yellowSeconds = found->yellowSeconds;
                    light.redSeconds = found->redSeconds;
                    light.offsetSeconds = found->offsetSeconds;
                    light.externallyControlled = found->externallyControlled;
                    light.externalPhase = found->externalPhase;
                }
            }
        active_ = false;
        original_.clear();
    }
    double RandomDemand::arrival(double now, double rate) { return rate <= 0 ? std::numeric_limits<double>::infinity() : now + std::exponential_distribution<double>(rate)(random_); }
    void RandomDemand::draw(DemandSource &source, double now)
    {
        bool quiet = std::bernoulli_distribution(config_.zeroProbability)(random_);
        source.rate = quiet ? 0 : std::exp(std::uniform_real_distribution<double>(std::log(std::max(.000001, config_.minimum)), std::log(config_.maximum))(random_));
        source.nextChange = now + std::uniform_real_distribution<double>(config_.changeMin, config_.changeMax)(random_);
        source.nextArrival = arrival(now, source.rate);
        events_.push_back({now, source.rate, source.node});
    }
    void RandomDemand::begin(std::vector<DemandSource> sources, const DemandConfig &config, double now)
    {
        if (!std::isfinite(config.minimum) || !std::isfinite(config.maximum) || !std::isfinite(config.changeMin) || !std::isfinite(config.changeMax) || !std::isfinite(config.zeroProbability) || config.minimum < 0 || config.maximum <= 0 || config.maximum < config.minimum || config.maximum > 100 || config.changeMin <= 0 || config.changeMax < config.changeMin || config.zeroProbability < 0 || config.zeroProbability > 1)
            throw std::invalid_argument("Invalid randomized demand configuration");
        config_ = config;
        sources_ = std::move(sources);
        events_.clear();
        random_.seed(config.seed);
        active_ = true;
        for (auto &source : sources_)
            draw(source, now);
    }
    void RandomDemand::update(double now)
    {
        if (!std::isfinite(now) || now < 0)
            throw std::invalid_argument("Invalid demand clock");
        if (active_)
            for (auto &source : sources_)
                while (std::min(source.nextArrival, source.nextChange) <= now + 1e-9)
                {
                    if (source.nextArrival < source.nextChange)
                    {
                        ++source.pendingArrivals;
                        source.nextArrival = arrival(source.nextArrival, source.rate);
                    }
                    else
                        draw(source, source.nextChange);
                }
    }
    bool RandomDemand::due(int node, double now)
    {
        if (!active_)
            return false;
        update(now);
        auto source = std::find_if(sources_.begin(), sources_.end(), [&](auto &s)
                                   { return s.node == node; });
        if (source == sources_.end() || !source->pendingArrivals)
            return false;
        --source->pendingArrivals;
        return true;
    }
    std::vector<DemandEvent> RandomDemand::takeEvents()
    {
        auto result = std::move(events_);
        events_.clear();
        return result;
    }
    void TrainingRecorder::open(const std::string &directory, std::uint32_t seed, const QueueConfig &queue, const DemandConfig &demand, double maxRed, double tr, double yellow, double clearance, int groupCount, const TrainingOptions &options)
    {
        if (options.lateSelection && (!options.practical || !options.greenHistory))
            throw std::invalid_argument("Late selection requires green-history classification inputs");
        if (options.practical && options.greenHistory && options.rewardProfile == RewardProfile::Legacy)
            throw std::invalid_argument("Green-history recordings need max_wait_v1 or mean_max_wait_v2 rewards");
        if (!std::isfinite(maxRed) || maxRed < 0 || maxRed > 3600 || (maxRed > 0 && maxRed < tr + options.minGreen))
            throw std::invalid_argument("Invalid maximum-red setting");
        maxRedEnabled_ = maxRed > 0;
        if (!std::isfinite(options.tg) || options.tg < 0 || options.tg > 120 || !std::isfinite(options.switchPenalty) || options.switchPenalty < 0 || !std::isfinite(options.decisionInterval) || options.decisionInterval <= 0)
            throw std::invalid_argument("Invalid training timing or switching penalty");
        options_ = options;
        if (options.practical)
        {
            std::vector<TrafficLight> lights;
            std::vector<SignalRegion> regions;
            configureTrainingCameras(lights, regions, queue);
        }
        if (groupCount < 1 || groupCount > maximumSignalGroups)
            throw std::invalid_argument("Invalid training group count");
        groupCount_ = groupCount;
        if (options_.groupOrder != GroupOrder::Free && options_.groupOrder != GroupOrder::Fixed)
            throw std::invalid_argument("Unknown group order");
        if (!options_.cameras.empty())
        {
            if (options_.greenHistory && !options_.cameraTiming)
                throw std::invalid_argument("Green-history camera data also requires camera queue ages");
            if (!options_.practical || options_.cameras.size() > 1024)
                throw std::invalid_argument("Separate cameras require classification mode and at most 1024 cameras");
            std::sort(options_.cameras.begin(), options_.cameras.end(), [](const auto &a, const auto &b)
                      { return a.lightId < b.lightId; });
            std::uint64_t previous = 0;
            for (const auto &c : options_.cameras)
            {
                if (c.lightId <= previous || c.group < 0 || c.group >= groupCount_)
                    throw std::invalid_argument("Invalid camera ID/group mapping");
                previous = c.lightId;
            }
        }
        if (options_.episode.maximumVehicles)
        {
            options_.episodes.validate();
            if (!std::isfinite(options_.episode.speedFactor) || options_.episode.speedFactor < .1 || options_.episode.speedFactor > 5 || options_.episode.maximumVehicles < 1 || options_.episode.maximumVehicles > 10000 || !options_.episode.index || options_.episode.seed != seed ||
                (options_.episodes.randomizeVehicleLimit && (options_.episode.maximumVehicles < options_.episodes.minimumVehicles || options_.episode.maximumVehicles > options_.episodes.maximumVehicles)))
                throw std::invalid_argument("Training episode metadata does not match its chosen seed/vehicle limit");
        }
        if (options_.vehicleRemoval && (!std::isfinite(options_.vehicleRemoval->junctionTimeoutSeconds) || options_.vehicleRemoval->junctionTimeoutSeconds < 1 || options_.vehicleRemoval->junctionTimeoutSeconds > 3600))
            throw std::invalid_argument("Open-junction timeout must be 1-3600 seconds");
        close();
        rewardClockInitialized_ = false;
        rewardTrace_.clear();
        lastRewardTrace_.clear();
        auto path = std::filesystem::u8path(directory);
        if (std::filesystem::exists(path) && !std::filesystem::is_empty(path))
            throw std::invalid_argument("Training directory must be new or empty; existing data will not be overwritten");
        std::filesystem::create_directories(path);
        directory_ = directory;
        seed_ = seed;
        sessionId_ = options.sessionId.empty() ? path.filename().u8string() : options.sessionId;
        if (sessionId_.find_first_not_of("abcdefghijklmnopqrstuvwxyzABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789-_.") != std::string::npos)
            throw std::invalid_argument("Invalid training session ID");
        auto file = [&](std::ofstream &stream, const char *name)
        {try{stream.exceptions(std::ios::badbit|std::ios::failbit);stream.open(path/name);stream<<std::setprecision(17);}catch(const std::ios_base::failure& failure){throw std::runtime_error("Cannot open training recording '"+(path/name).u8string()+"': "+failure.what());} };
        file(groups_, "groups.csv");
        file(lights_, "lights.csv");
        file(waits_, "wait_episodes.csv");
        file(rates_, "spawn_rates.csv");
        file(spawns_, "spawn_attempts.csv");
        file(transitions_, "transitions.jsonl");
        file(queueChanges_, "camera_queue_changes.csv");
        queueChanges_ << "time_s,signal_id,group,previous_queue_code,queue_code,previous_duration_s\n";
        const char *header = "time_s,id,queue_code,queue_label,visible_queue_m,queued_vehicles,camera_limit,phase,phase_age_s,red_age_s,tr_remaining_s,wait_count,wait_min_s,wait_max_s,wait_median_s,wait_mean_s,density,tg_remaining_s,visible_vehicles,approach_flow_rate,queue_age_s,queue_changed_at_s,time_since_green_s,last_green_at_s\n";
        groups_ << header;
        lights_ << header;
        waits_ << "episode,vehicle_id,signal_id,group,first_stop_s,end_s,cumulative_wait_s,stop_bursts,outcome\n";
        rates_ << "time_s,node_id,vehicles_per_s\n";
        spawns_ << "time_s,node_id,rate,inserted\n";
        std::ofstream meta(path / "metadata.json");
        meta << std::setprecision(17) << "{\"schema\":" << (options_.lateSelection ? 9 : options_.practical && options_.greenHistory ? 8
                                                                                     : !options_.cameras.empty()                     ? (options_.cameraTiming ? 7 : 6)
                                                                                     : options_.practical                            ? 5
                                                                                     : groupCount_ == 2                              ? 2
                                                                                                                                     : 3)
             << ",\"group_count\":" << groupCount_ << ",\"group_order\":\"" << groupOrderName(options_.groupOrder) << "\",\"seed\":" << seed << ",\"camera_range_m\":" << queue.horizon << ",\"short_limit_m\":" << queue.shortLimit << ",\"moderate_limit_m\":" << queue.moderateLimit << ",\"stopped_speed_m_s\":" << queue.stoppedSpeed << ",\"max_red_enabled\":" << (maxRedEnabled_ ? "true" : "false") << ",\"max_red_s\":" << maxRed << ",\"Tr_s\":" << tr << ",\"Tg_s\":" << options_.tg << ",\"min_green_s\":" << options_.minGreen << ",\"decision_interval_s\":" << options_.decisionInterval << ",\"switch_penalty\":" << options_.switchPenalty << ",\"yellow_s\":" << yellow << ",\"extra_clearance_s\":" << clearance << ",\"rate_min\":" << demand.minimum << ",\"rate_max\":" << demand.maximum << ",\"rate_change_min_s\":" << demand.changeMin << ",\"rate_change_max_s\":" << demand.changeMax << ",\"zero_rate_probability\":" << demand.zeroProbability;
        meta << ",\"controller_mode\":\"" << (options_.lateSelection ? "late_green_v1" : "committed_v1") << "\"";
        if (options_.practical && (options_.lateSelection || options_.rewardProfile == RewardProfile::SumMaxWaitV3))
            meta << ",\"reward_discounting\":\"continuous_rate_trace_v1\"";
        if (options_.vehicleRemoval)
            meta << ",\"remove_stopped_open_junctions\":" << (options_.vehicleRemoval->junctionEnabled ? "true" : "false") << ",\"open_junction_timeout_s\":" << options_.vehicleRemoval->junctionTimeoutSeconds;
        meta << ",\"speed_sampling\":\"clamped_gaussian\",\"speed_units\":\"m/s\"";
        if (options_.episode.maximumVehicles)
            meta << ",\"max_vehicles\":" << options_.episode.maximumVehicles << ",\"episode_index\":" << options_.episode.index << ",\"episode_base_seed\":" << options_.episodeBaseSeed
                 << ",\"episode_reset_interval_s\":" << (options_.episodes.automaticReset ? options_.episodes.duration : 0.) << ",\"randomize_max_vehicles\":" << (options_.episodes.randomizeVehicleLimit ? "true" : "false")
                 << ",\"max_vehicles_min\":" << options_.episodes.minimumVehicles << ",\"max_vehicles_max\":" << options_.episodes.maximumVehicles << ",\"randomize_seed\":" << (options_.episodes.randomizeSeed ? "true" : "false") << ",\"speed_factor\":" << options_.episode.speedFactor << ",\"randomize_speed_factor\":" << (options_.episodes.randomizeSpeedFactor ? "true" : "false")
                 << ",\"speed_factor_min\":" << options_.episodes.minimumSpeedFactor << ",\"speed_factor_max\":" << options_.episodes.maximumSpeedFactor;
        if (!options_.cameras.empty())
        {
            meta << ",\"voluntary_action_rule\":\"red_and_any_camera_nonempty\",\"observation_schema\":\"" << (options_.lateSelection ? "traffic_queue_cameras_v4" : options_.greenHistory ? "traffic_queue_cameras_v3"
                                                                                                                                                                 : options_.cameraTiming   ? "traffic_queue_cameras_v2"
                                                                                                                                                                                           : "traffic_queue_cameras_v1")
                 << "\",\"features_per_camera\":" << (options_.cameraTiming ? 2 : 1) << ",\"features_per_group\":" << (options_.greenHistory ? 5 : 4) << ",\"camera_count\":" << options_.cameras.size() << ",\"observation_size\":" << options_.cameras.size() * (options_.cameraTiming ? 2 : 1) + (options_.greenHistory ? 5 : 4) * groupCount_ << ",\"camera_layout\":[";
            for (std::size_t i = 0; i < options_.cameras.size(); ++i)
            {
                if (i)
                    meta << ',';
                const auto &c = options_.cameras[i];
                meta << "{\"signal_id\":" << c.lightId << ",\"group\":" << c.group << '}';
            }
            meta << "],\"feature_names\":[";
            for (const auto &c : options_.cameras)
                meta << "\"camera_" << c.lightId << "_queue_code\",";
            if (options_.cameraTiming)
                for (const auto &c : options_.cameras)
                    meta << "\"camera_" << c.lightId << "_queue_age_s\",";
            for (int g = 0; g < groupCount_; ++g)
            {
                for (const char *f : {"phase", "phase_age_s", "tr_remaining_s", "tg_remaining_s"})
                {
                    if (g || std::string(f) != "phase")
                        meta << ',';
                    meta << "\"group_" << g + 1 << '_' << f << '"';
                }
                if (options_.greenHistory)
                    meta << ",\"group_" << g + 1 << "_time_since_green_s\"";
            }
            meta << ']';
        }
        else if (options_.practical && options_.greenHistory)
            meta << ",\"voluntary_action_rule\":\"red_and_nonempty_queue\",\"observation_schema\":\"" << (options_.lateSelection ? "traffic_queue_class_v3" : "traffic_queue_class_v2") << "\",\"features_per_group\":6,\"feature_names\":[\"queue_code\",\"phase\",\"phase_age_s\",\"tr_remaining_s\",\"tg_remaining_s\",\"time_since_green_s\"]";
        else if (options_.practical)
            meta << ",\"voluntary_action_rule\":\"red_and_nonempty_queue\",\"observation_schema\":\"traffic_queue_class_v1\",\"features_per_group\":5,\"feature_names\":[\"queue_code\",\"phase\",\"phase_age_s\",\"tr_remaining_s\",\"tg_remaining_s\"]";
        else
            meta << ",\"observation_schema\":\"traffic_v2\",\"features_per_group\":14,\"feature_names\":[\"queue_code\",\"visible_queue_m\",\"queued_vehicles\",\"camera_limit\",\"phase\",\"phase_age_s\",\"red_age_s\",\"tr_remaining_s\",\"wait_count\",\"wait_min_s\",\"wait_max_s\",\"wait_median_s\",\"wait_mean_s\",\"density\"]";
        if (options_.practical && options_.greenHistory)
            meta << ",\"fairness_features\":true,\"green_history_rule\":\"since_last_green_start\"";
        if (options_.practical && options_.rewardProfile == RewardProfile::SumMaxWaitV3)
            meta << ",\"reward_version\":\"sum_max_wait_v3\",\"max_wait_threshold_s\":0,\"max_wait_penalty_weight\":1,\"max_wait_penalty_curve\":\"squared_wait\",\"max_wait_scale_s\":" << adaptiveWaitScaleSeconds << ",\"delay_population\":\"camera_visible_stopped_vehicles\"";
        else if (options_.practical && options_.rewardProfile == RewardProfile::MeanMaxWaitV2)
            meta << ",\"reward_version\":\"mean_max_wait_v2\",\"max_wait_threshold_s\":0,\"max_wait_penalty_weight\":1,\"max_wait_penalty_curve\":\"squared_wait\",\"max_wait_scale_s\":" << adaptiveWaitScaleSeconds << ",\"mean_wait_scale_s\":" << adaptiveWaitScaleSeconds << ",\"mean_wait_penalty_weight\":1,\"mean_wait_population\":\"active_vehicles_since_last_signal\"";
        else if (options_.practical && options_.greenHistory && options_.rewardProfile == RewardProfile::MaxWaitV1)
            meta << ",\"reward_version\":\"max_wait_v1\",\"max_wait_threshold_s\":" << maxWaitThresholdSeconds << ",\"max_wait_penalty_weight\":" << maxWaitPenaltyWeight << ",\"max_wait_penalty_curve\":\"squared_excess\"";
        meta << ",\"session_id\":\"" << sessionId_ << "\",\"queue_codes\":{\"0\":\"none\",\"1\":\"short\",\"2\":\"moderate\",\"3\":\"long\"},\"hold_action\":" << groupCount_ << ",\"action_codes\":{";
        for (int g = 0; g < groupCount_; ++g)
        {
            if (g)
                meta << ',';
            meta << '"' << g << "\":\"request_group_" << g + 1 << '"';
        }
        meta << ",\"" << groupCount_ << "\":\"hold\"},\"action_rule\":\"group index requests green; group_count holds\",\"flow_window_s\":15,\"mandatory_timer_order\":[\"Tg\",\"yellow\",\"Tr\"],\"locked_action_rule\":\"hold_only\",\"reward\":\"" << (options_.practical ? (options_.greenHistory ? "negative camera stopped-vehicle seconds minus integrated excessive current stop penalty minus actual switch penalty" : "negative camera stopped-vehicle seconds minus actual switch penalty") : "negative incremental signal wait seconds") << "\"}\n";
    }
    void TrainingRecorder::sample(const TrainingSnapshot &snapshot)
    {
        if (!active())
            return;
        for (std::size_t group = 0; group < snapshot.groups.size(); ++group)
            row(groups_, snapshot.time, group, snapshot.groups[group]);
        for (const auto &[id, q] : snapshot.lights)
            row(lights_, snapshot.time, id, q);
    }
    void TrainingRecorder::waits(const std::vector<WaitEpisode> &episodes)
    {
        if (active())
            for (const auto &e : episodes)
                waits_ << e.episode << ',' << e.vehicle << ',' << e.light << ',' << e.group << ',' << e.firstStop << ',' << e.end << ',' << e.wait << ',' << e.bursts << ',' << e.outcome << '\n';
    }
    void TrainingRecorder::queueChanges(const std::vector<QueueChange> &events)
    {
        if (active())
            for (const auto &e : events)
                queueChanges_ << e.time << ',' << e.light << ',' << e.group << ',' << e.previous << ',' << e.current << ',' << e.previousDuration << '\n';
    }
    void TrainingRecorder::demand(const std::vector<DemandEvent> &events)
    {
        if (active())
            for (auto e : events)
                rates_ << e.time << ',' << e.node << ',' << e.rate << '\n';
    }
    void TrainingRecorder::spawn(double now, int node, double rate, bool inserted)
    {
        if (active())
            spawns_ << now << ',' << node << ',' << rate << ',' << inserted << '\n';
    }
    namespace
    {
        double waitCost(const TrainingOptions &options, const TrainingSnapshot &state, const TrainingSnapshot &next)
        {
            if (options.rewardProfile == RewardProfile::SumMaxWaitV3)
                return next.maxStopPenalty - state.maxStopPenalty;
            if (options.rewardProfile == RewardProfile::MeanMaxWaitV2)
                return next.meanWaitPenalty - state.meanWaitPenalty + next.maxStopPenalty - state.maxStopPenalty;
            return options.greenHistory && options.rewardProfile == RewardProfile::MaxWaitV1 ? next.maxWaitPenalty - state.maxWaitPenalty : 0.;
        }
    }
    void TrainingRecorder::accrue(const TrainingSnapshot &state)
    {
        if (!active() || !options_.practical || (!options_.lateSelection && options_.rewardProfile != RewardProfile::SumMaxWaitV3))
            return;
        const TrainingSnapshot zero;
        const double cost = state.observedDelay + waitCost(options_, zero, state);
        if (!rewardClockInitialized_)
        {
            rewardClockInitialized_ = true;
            rewardClock_ = state.time;
            rewardCost_ = cost;
            rewardSwitches_ = state.switches;
            return;
        }
        const double dt = state.time - rewardClock_, delta = cost - rewardCost_;
        if (dt < -1e-8 || delta < -1e-6 || state.switches < rewardSwitches_)
            throw std::invalid_argument("Reward trace clock/cost moved backwards");
        if (state.switches > rewardSwitches_ && options_.switchPenalty > 0)
            rewardTrace_.push_back({rewardClock_, 0, options_.switchPenalty * (state.switches - rewardSwitches_)});
        if (dt > 1e-10)
            rewardTrace_.push_back({rewardClock_, dt, std::max(0., delta)});
        else if (delta > 1e-8)
            rewardTrace_.push_back({state.time, 0, delta});
        rewardClock_ = state.time;
        rewardCost_ = cost;
        rewardSwitches_ = state.switches;
    }
    double TrainingRecorder::reward(const TrainingSnapshot &state, const TrainingSnapshot &next) const { return options_.practical ? -(next.observedDelay - state.observedDelay) - waitCost(options_, state, next) - options_.switchPenalty * (next.switches - state.switches) : -(next.totalWait - state.totalWait); }
    std::vector<double> TrainingRecorder::rewards(const TrainingSnapshot &state, const TrainingSnapshot &next) const
    {
        std::vector<double> result(state.groups.size());
        int active = 0;
        for (const auto &q : state.groups)
            active += q.phase >= 0;
        for (std::size_t g = 0; g < result.size(); ++g)
        {
            result[g] = options_.practical ? -(next.observedDelayByGroup.at(g) - state.observedDelayByGroup.at(g)) : -(next.totalWaitByGroup.at(g) - state.totalWaitByGroup.at(g));
            if (options_.practical && (state.groups[g].phase >= 0 || active == 0))
                result[g] -= waitCost(options_, state, next) / (active ? active : result.size());
            if (options_.practical && (state.groups[g].phase >= 0 || active == 0))
                result[g] -= options_.switchPenalty * (next.switches - state.switches) / (active ? active : result.size());
        }
        return result;
    }
    void TrainingRecorder::transition(const TrainingSnapshot &state, int requested, const TrainingSnapshot &next, bool done, bool forced, std::vector<int> agentActions)
    {
        if (!active())
            return;
        int count = static_cast<int>(state.groups.size());
        if (count != groupCount_ || next.groups.size() != state.groups.size() || state.totalWaitByGroup.size() != state.groups.size() || next.totalWaitByGroup.size() != state.groups.size())
            throw std::invalid_argument("Training group dimensions changed during recording");
        if (next.time < state.time || next.switches < state.switches)
            throw std::invalid_argument("Training transition clock/counter moved backwards");
        if (forced && !maxRedEnabled_)
            throw std::invalid_argument("Forced maximum-red transition recorded while maximum red is disabled");
        if (options_.practical && (state.actionMask.size() != static_cast<std::size_t>(count + 1) || next.actionMask.size() != state.actionMask.size() || requested >= count || requested < -1 || !state.actionMask[requested < 0 ? count : requested]))
            throw std::invalid_argument("Training action does not match its legal mask");
        if (options_.practical && (options_.lateSelection || options_.rewardProfile == RewardProfile::SumMaxWaitV3))
        {
            if (!rewardClockInitialized_)
                accrue(state);
            accrue(next);
            lastRewardTrace_.clear();
            double total = 0;
            for (auto part : rewardTrace_)
            {
                part.offset -= state.time;
                if (part.offset < -1e-7 || part.offset + part.duration > next.time - state.time + 1e-6)
                    throw std::invalid_argument("Reward trace crosses a decision boundary");
                part.offset = std::max(0., part.offset);
                lastRewardTrace_.push_back(part);
                total += part.cost;
            }
            if (std::abs(total + reward(state, next)) > 1e-5 * (1 + total))
                throw std::invalid_argument("Reward trace does not match physical waiting cost");
            rewardTrace_.clear();
        }
        if (agentActions.empty())
        {
            agentActions.assign(count, 0);
            if (requested >= 0)
                agentActions.at(requested) = 1;
        }
        if (agentActions.size() != state.groups.size())
            throw std::invalid_argument("Agent actions must match training groups");
        transitions_ << "{\"session_id\":\"" << sessionId_ << "\",\"schema\":" << (options_.lateSelection ? 9 : options_.practical && options_.greenHistory ? 8
                                                                                                            : !options_.cameras.empty()                     ? (options_.cameraTiming ? 7 : 6)
                                                                                                            : options_.practical                            ? 5
                                                                                                            : count == 2                                    ? 2
                                                                                                                                                            : 3)
                     << ",\"group_count\":" << count << ",\"group_order\":\"" << groupOrderName(options_.groupOrder) << "\",\"features_per_group\":" << (!options_.cameras.empty() ? (options_.greenHistory ? 5 : 4) : options_.practical ? classificationFeatureCount + (options_.greenHistory ? 1 : 0)
                                                                                                                                                                                                                                          : 14)
                     << ",\"seed\":" << seed_ << ",\"time\":" << state.time << ",\"next_time\":" << next.time << ",\"duration_s\":" << next.time - state.time << ",\"observation\":";
        array(transitions_, state, options_.practical, options_.cameras, options_.cameraTiming, options_.greenHistory);
        if (options_.practical)
        {
            auto codes = [&](const TrainingSnapshot &snapshot)
            {transitions_<<'[';for(std::size_t g=0;g<snapshot.groups.size();++g){if(g)transitions_<<',';transitions_<<snapshot.groups[g].category;}transitions_<<']'; };
            transitions_ << ",\"queue_code\":";
            codes(state);
            transitions_ << ",\"next_queue_code\":";
            codes(next);
        }
        if (!options_.cameras.empty())
        {
            transitions_ << ",\"camera_count\":" << options_.cameras.size();
            auto codes = [&](const char *key, const TrainingSnapshot &snapshot)
            {transitions_<<",\""<<key<<"\":[";for(std::size_t i=0;i<options_.cameras.size();++i){if(i)transitions_<<',';transitions_<<snapshot.lights.at(options_.cameras[i].lightId).category;}transitions_<<']'; };
            codes("camera_queue_code", state);
            codes("next_camera_queue_code", next);
            if (options_.cameraTiming)
            {
                auto times = [&](const char *key, const TrainingSnapshot &snapshot, bool changed)
                {transitions_<<",\""<<key<<"\":[";for(std::size_t i=0;i<options_.cameras.size();++i){if(i)transitions_<<',';const auto& q=snapshot.lights.at(options_.cameras[i].lightId);transitions_<<(changed?q.queueChanged:q.queueAge);}transitions_<<']'; };
                times("camera_queue_age_s", state, false);
                times("next_camera_queue_age_s", next, false);
                times("camera_queue_changed_at_s", state, true);
                times("next_camera_queue_changed_at_s", next, true);
            }
        }
        if (options_.practical && options_.greenHistory)
        {
            auto clocks = [&](const char *key, const TrainingSnapshot &snapshot, bool timestamp)
            {transitions_<<",\""<<key<<"\":[";for(std::size_t g=0;g<snapshot.groups.size();++g){if(g)transitions_<<',';transitions_<<(timestamp?snapshot.groups[g].lastGreenAt:snapshot.groups[g].sinceGreen);}transitions_<<']'; };
            clocks("time_since_green_s", state, false);
            clocks("next_time_since_green_s", next, false);
            clocks("last_green_at_s", state, true);
            clocks("next_last_green_at_s", next, true);
            transitions_ << ",\"current_max_stop_s\":" << state.currentMaxStop << ",\"next_current_max_stop_s\":" << next.currentMaxStop << ",\"max_wait_penalty_delta\":" << ((options_.rewardProfile == RewardProfile::MeanMaxWaitV2 || options_.rewardProfile == RewardProfile::SumMaxWaitV3) ? next.maxStopPenalty - state.maxStopPenalty : next.maxWaitPenalty - state.maxWaitPenalty) << ",\"reward_components\":{\"stopped_vehicle_seconds\":" << next.observedDelay - state.observedDelay << ",\"max_wait_penalty\":" << ((options_.rewardProfile == RewardProfile::MeanMaxWaitV2 || options_.rewardProfile == RewardProfile::SumMaxWaitV3) ? next.maxStopPenalty - state.maxStopPenalty : next.maxWaitPenalty - state.maxWaitPenalty) << ",\"switch_penalty\":" << options_.switchPenalty * (next.switches - state.switches) << '}';
        }
        if (options_.practical && (options_.rewardProfile == RewardProfile::MeanMaxWaitV2 || options_.rewardProfile == RewardProfile::SumMaxWaitV3))
        {
            transitions_ << ",\"reward_version\":\"" << rewardProfileName(options_.rewardProfile) << "\",\"current_mean_stop_s\":" << state.currentMeanStop << ",\"next_current_mean_stop_s\":" << next.currentMeanStop << ",\"mean_wait_penalty_delta\":" << (options_.rewardProfile == RewardProfile::SumMaxWaitV3 ? 0. : next.meanWaitPenalty - state.meanWaitPenalty) << ",\"adaptive_max_wait_penalty_delta\":" << next.maxStopPenalty - state.maxStopPenalty;
            transitions_ << ",\"delay_reward_components\":{\"stopped_vehicle_seconds\":" << next.observedDelay - state.observedDelay << ",\"mean_wait_penalty\":" << (options_.rewardProfile == RewardProfile::SumMaxWaitV3 ? 0. : next.meanWaitPenalty - state.meanWaitPenalty) << ",\"max_wait_penalty\":" << next.maxStopPenalty - state.maxStopPenalty << ",\"switch_penalty\":" << options_.switchPenalty * (next.switches - state.switches) << '}';
        }
        transitions_ << ",\"removed_open_junction_vehicles\":" << state.removedOpenJunctionVehicles << ",\"next_removed_open_junction_vehicles\":" << next.removedOpenJunctionVehicles;
        if (options_.episode.maximumVehicles)
            transitions_ << ",\"max_vehicles\":" << options_.episode.maximumVehicles << ",\"episode_index\":" << options_.episode.index << ",\"speed_factor\":" << options_.episode.speedFactor;
        transitions_ << ",\"action\":" << (requested < 0 ? count : requested) << ",\"agent_actions\":[";
        for (int g = 0; g < count; ++g)
        {
            if (g)
                transitions_ << ',';
            transitions_ << agentActions[g];
        }
        auto groupRewards = rewards(state, next);
        transitions_ << "],\"reward\":" << reward(state, next) << ",\"rewards\":[";
        for (int g = 0; g < count; ++g)
        {
            if (g)
                transitions_ << ',';
            transitions_ << groupRewards[g];
        }
        transitions_ << "],\"next_observation\":";
        array(transitions_, next, options_.practical, options_.cameras, options_.cameraTiming, options_.greenHistory);
        auto mask = [&](const std::vector<int> &values)
        {transitions_<<'[';for(std::size_t i=0;i<values.size();++i){if(i)transitions_<<',';transitions_<<values[i];}transitions_<<']'; };
        transitions_ << ",\"action_mask\":";
        mask(state.actionMask);
        transitions_ << ",\"next_action_mask\":";
        mask(next.actionMask);
        if (options_.lateSelection)
            transitions_ << ",\"controller_mode\":\"late_green_v1\",\"decision_kind\":\"" << (state.selectingGreen ? "select_green" : state.decisionReady ? "green"
                                                                                                                                                          : "locked")
                         << "\",\"next_decision_kind\":\"" << (next.selectingGreen ? "select_green" : next.decisionReady ? "green"
                                                                                                                         : "locked")
                         << "\"";
        if (options_.practical && (options_.lateSelection || options_.rewardProfile == RewardProfile::SumMaxWaitV3))
        {
            transitions_ << ",\"reward_discounting\":\"continuous_rate_trace_v1\",\"reward_trace\":[";
            for (std::size_t i = 0; i < lastRewardTrace_.size(); ++i)
            {
                if (i)
                    transitions_ << ',';
                const auto &part = lastRewardTrace_[i];
                transitions_ << '[' << part.offset << ',' << part.duration << ',' << part.cost << ']';
            }
            transitions_ << ']';
        }
        transitions_ << ",\"observed_delay_delta_s\":" << next.observedDelay - state.observedDelay << ",\"switches_during_transition\":" << next.switches - state.switches << ",\"decision\":" << (state.decisionReady ? "true" : "false") << ",\"terminated\":false,\"truncated\":" << (done ? "true" : "false") << ",\"done\":" << (done ? "true" : "false") << ",\"max_red_enabled\":" << (maxRedEnabled_ ? "true" : "false") << ",\"forced_switch\":" << (forced ? "true" : "false") << "}\n";
    }
    void TrainingRecorder::close()
    {
        std::string failure;
        for (auto item : {std::pair<std::ofstream *, const char *>{&groups_, "groups.csv"}, {&lights_, "lights.csv"}, {&waits_, "wait_episodes.csv"}, {&rates_, "spawn_rates.csv"}, {&spawns_, "spawn_attempts.csv"}, {&transitions_, "transitions.jsonl"}, {&queueChanges_, "camera_queue_changes.csv"}})
        {
            auto &stream = *item.first;
            const auto mask = stream.exceptions();
            try
            {
                if (stream.is_open())
                    stream.close();
            }
            catch (const std::ios_base::failure &error)
            {
                if (failure.empty())
                    failure = "Cannot flush/close training recording '" + (std::filesystem::u8path(directory_) / item.second).u8string() + "': " + error.what();
                stream.exceptions(std::ios::goodbit);
                if (stream.is_open())
                    stream.close();
            }
            stream.clear();
            stream.exceptions(mask);
        }
        if (!failure.empty())
            throw std::runtime_error(failure + ". The run files are preserved; check storage space and access permissions.");
    }
}
