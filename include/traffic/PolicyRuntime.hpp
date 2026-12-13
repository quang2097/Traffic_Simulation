#pragma once
#include "traffic/SignalLearning.hpp"
#include "traffic/TrainingData.hpp"
#include <future>
#include <memory>
#include <string>

namespace traffic
{
    struct PolicyReply
    {
        enum Kind
        {
            Ready,
            Action,
            SelectModel,
            Error,
            HoldAction
        } kind = Error;
        std::string message;
        std::array<double, 2> green{};
        bool training = false;
        bool practical = false;
        bool classification = false;
        bool legacyGroups = false;
        int groups = 2;
        std::vector<int> requests;
        double tg = 5, minGreen = 5, tr = 8, yellow = 3, maxRed = 60, interval = 1, camera = 50;
        double shortLimit = 15, moderateLimit = 35;
        int timingMask = 511; // Supplied metadata fields; missing notebook settings stay configured.
        GroupOrder groupOrder = GroupOrder::Free;
        std::vector<SignalRegion> cameras;
        bool cameraTiming = false;
        bool greenHistory = false, lateSelection = false;
        bool removeStoppedOpenJunctions = true;
        double openJunctionTimeout = 3;
        double inferenceMilliseconds = 0;
    };
    class PolicyRuntime
    {
    public:
        PolicyRuntime() = default;
        ~PolicyRuntime();
        void load(const std::string &python, const std::string &script, const std::string &weights, const std::string &algorithm);
        void request(const SignalObservation &observation);
        void requestTraining(const TrainingSnapshot &observation, std::array<double, 2> mask);
        void requestPractical(const TrainingSnapshot &observation);
        bool poll(PolicyReply &reply);
        void shutdown();
        bool busy() const { return pending_.valid(); }
        bool loaded() const { return loaded_; }
        bool trainingSchema() const { return training_; }
        bool practicalSchema() const { return practical_; }
        bool classificationSchema() const { return classification_; }
        bool legacyGroupSchema() const { return legacyGroups_; }
        bool groupedSchema() const { return practical_ || legacyGroups_; }
        int groupCount() const { return groups_; }
        const PolicyReply &contract() const { return contract_; }
        std::uint32_t workerProcessId() const;
        std::uint64_t completedInferences() const { return completedInferences_; }
        double lastInferenceMilliseconds() const { return lastInferenceMilliseconds_; }

    private:
        struct Worker;
        std::shared_ptr<Worker> worker_;
        std::future<PolicyReply> pending_;
        bool loaded_ = false, training_ = false;
        bool practical_ = false, classification_ = false, legacyGroups_ = false;
        int groups_ = 2;
        PolicyReply contract_;
        std::uint64_t completedInferences_ = 0;
        double lastInferenceMilliseconds_ = 0;
    };
}
