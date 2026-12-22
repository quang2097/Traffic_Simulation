#pragma once
#include "traffic/Simulation.hpp"
#include "traffic/StepBatch.hpp"
#include "traffic/NodeGraph.hpp"
#include "traffic/SumoBackend.hpp"
#include "traffic/PolicyRuntime.hpp"
#include "traffic/TrainingData.hpp"
#include "traffic/TrainingDataset.hpp"
#include "traffic/SimulationResults.hpp"
#include "traffic/SimulationTesting.hpp"
#include <string>
#include <map>
#include <set>

namespace traffic
{
    class ConfigurationAssets;
    enum class SimulationEngine
    {
        Native,
        Sumo
    };
    class SimulationView
    {
    public:
        explicit SimulationView(const char *initialMap = nullptr, SimulationEngine engine = SimulationEngine::Native);
        ~SimulationView();
        void frame(double realSeconds);
        bool isAdvancing() const { return running_ || stepBatch_.active(); }
        void selectEngine(SimulationEngine engine);
        SimulationEngine engine() const { return engine_; }
        bool engineReady() const { return engineReady_; }
        bool editorActionActive() const;
        void cancelEditorAction();

    private:
        friend struct SimulationViewTestAccess;
        void reset();
        void controls();
        void workflowNavigation();
        void setupChecklist(bool forPolicy = false);
        void simulationControls();
        void menuBar();
        void fileAction(int action);
        void configurationPanel();
        void configurationFileAction(bool save);
        void saveConfiguration(const std::string &path);
        void loadConfiguration(const std::string &path);
        void validateConfigurationSettings() const;
        template <class Fields>
        void configurationFields(Fields &fields);
        std::shared_ptr<ConfigurationAssets> configurationAssets_;
        char configurationPath_[2048] = "simulation.traffic";
        std::string configurationStatus_;
        bool configurationIncludeWeights_ = true, configurationPolicyPending_ = false, configurationEnablePolicy_ = false, policyKeepConfiguration_ = false;
        int workspace_ = 0;
        int workflowPages_[5]{1, 0, 7, 8, 10};
        float sidebarWidth_ = 440;
        float sidebarDragStartX_ = 0, sidebarDragStartWidth_ = 440;
        bool sidebarResized_ = false, showMapLegend_ = true, showEditingOverlays_ = false;
        int setupFocus_ = 0;
        SimulationEngine engine_ = SimulationEngine::Native;
        bool engineReady_ = false, manualOpen_ = false, showInspector_ = false;
        int manualChapter_ = 0;
        char manualSearch_[128]{};
        void manual();
        void policyPanel();
        void pollPolicy(bool allowRequest = true);
        void stopPolicy();
        void trainingPanel();
        void greenCountdownControl();
        void resultsPanel();
        void testingPanel();
        void testingResults(bool compact = false);
        void startTesting();
        void beginTestTrial();
        void finishTestTrial(const std::string &reason, bool continuePlan = true);
        void stopTesting(const std::string &reason);
        void restoreTestSettings();
        void spawnTestDemand();
        void exportTestResults();
        void enableLoadedPolicy();
        void applyPolicyMetadata(const PolicyReply &contract, bool includeTg, bool includeCamera = false);
        SimulationTestConfig testConfig_, testRunConfig_;
        std::vector<SimulationTestTrial> testPlan_;
        std::size_t testTrial_ = 0;
        bool testActive_ = false, testNextTrial_ = false, testResetting_ = false;
        int testSavedSeed_ = 42, testSavedMaximum_ = 100, testSavedClock_ = 0;
        bool testSavedAutomatic_ = true;
        std::vector<std::pair<int, double>> testNodes_;
        std::vector<TrafficLight> testFixedLights_;
        std::vector<SignalRegion> testRegions_;
        ProportionalTestDemand testDemand_;
        std::uint64_t testPeakPopulation_ = 0;
        std::string testBatchId_, testStatus_ = "Configure a fixed-time or RL test, or run paired comparisons.";
        struct TestResultRow
        {
            SimulationResult snapshot;
            std::string controller, reason, runId;
            int seed = 42, repetition = 0;
            double seconds = 0, throughput = 0, meanStop = 0, maxStop = 0;
            std::uint64_t completed = 0, offered = 0, inserted = 0, active = 0, pending = 0, peakPopulation = 0, collisions = 0;
        };
        std::vector<TestResultRow> testResults_;
        int testSelectedRow_ = -1;
        char testResultsPath_[2048] = "results/testing-session.csv";
        std::map<std::string, std::set<std::string>> testExportedRuns_;
        SimulationResult resultSnapshot() const;
        void saveResult();
        char resultLabel_[256] = "Baseline", resultNotes_[1024]{}, resultsPath_[2048] = "results/comparison.csv";
        std::string resultRunId_, resultsStatus_;
        int runSeed_ = 42;
        void updateTraining();
        void stopTraining(const std::string &outcome = "stopped");
        void startTraining();
        void startTrainingEpisode();
        void restartTrainingEpisode(const std::string &reason = "manual_reset");
        TrainingSnapshot trainingSnapshot() const;
        SignalWaitTracker waitTracker_;
        HoldSignalController holdTiming_;
        RandomDemand randomDemand_;
        TrainingRecorder trainingRecorder_;
        TrainingDataset trainingDataset_;
        bool trainingAppend_ = true;
        TrainingEpisodeSettings trainingEpisodes_;
        TrainingEpisodeSequence trainingEpisodeSequence_;
        TrainingEpisodeChoice trainingEpisode_;
        bool trainingBatchActive_ = false, trainingRestarting_ = false;
        QueueConfig queueConfig_{15, 35, 50, .05, false};
        DemandConfig demandConfig_;
        double trainingMaxRed_ = 60, trainingTr_ = 8, trainingYellow_ = 3, trainingMinGreen_ = 5, trainingTg_ = 5, trainingSwitchPenalty_ = 0, trainingDecisionInterval_ = 1, trainingNextDecision_ = 0, trainingNextSample_ = 0;
        bool trainingLateSelection_ = true;
        bool trainingPractical_ = true, trainingMaxRedEnabled_ = true, trainingSeparateCameras_ = true;
        GroupOrder trainingGroupOrder_ = GroupOrder::Free;
        double trainingMaxRedSeconds() const { return trainingMaxRedEnabled_ ? trainingMaxRed_ : 0.; }
        int trainingAction_ = -1;
        bool trainingRandomActions_ = true, trainingRandomSpawns_ = true, trainingForced_ = false, policyHoldEnabled_ = false;
        TrainingSnapshot trainingPrevious_;
        std::mt19937 trainingRandom_{42};
        char trainingDirectory_[2048] = "build/training-data";
        std::string trainingStatus_ = "Record camera-limited queues, cumulative signal waits and seeded demand.";
        PolicyRuntime policyRuntime_;
        SignalTimingController policyTiming_;
        std::vector<SignalRegion> policyRegions_;
        SignalObservation policyObservation_;
        GroupSignalObservation policyGroupObservation_;
        char policyPath_[2048]{}, policyPython_[2048]{};
        int policyFamily_ = 0;
        double policyInterval_ = 1, policyYellow_ = 3, policyClearance_ = 1, policyNextDecision_ = 0;
        std::uint64_t policyEpoch_ = 0, policyRequestEpoch_ = 0;
        bool policySelectionRequest_ = false;
        bool policySelectModel_ = false, policyShowRegions_ = true, policyRestoreCamera_ = false;
        std::string policyStatus_ = "Load an exported policy and match its trained signal groups.", policyAlgorithm_;
        const char *editorActionLabel() const;
        void canvas();
        bool simulationDisplay_ = true;
        void inspector();
        void deleteSelectedVehicle();
        void refreshMap(bool pauseTraffic, bool importSignals = false);
        void addLight(Vec2 a, Vec2 b, bool permissive = false, Vec2 allowedA = {}, Vec2 allowedB = {}, Vec2 outDirection = {}, int anchorNode = -1);
        void setGreenCompletionTarget(TrafficLight &light, int node);
        void applyNormalTr(int junction, double seconds, double tg = 0);
        void applyFixedNormalCycle(int junction, double green, double yellow, double clearance, double tg = 0);
        double normalFixedGreen_ = 10, normalFixedYellow_ = 2;
        void setNormalLightGroup(int index, int junction, int group);
        void linkConnectedLights(int junction);
        void lightGroupEditor();
        void lightPopup();
        double normalTrDraft_ = 20, normalTgDraft_ = 5;
        void setNormalGroupTiming(int junction, int group, double green, double yellow, double red, double offset);
        void cancelPendingLine();
        void syncSignalMask();
        bool advanceTick(double seconds); // True when the engine accepts this time quantum; false while waiting.
        bool applyGraph(const NodeGraph &graph);
        void nodePopup();
        void roadSections(int road);
        bool laneConnectionsPopup();
        void toggleLaneExit(int road, int direction, int lane);
        bool applyLaneExitDraft();
        bool laneExitEditorOpen_ = false, turnDirty_ = false;
        int exitRoadChoice_ = -1, exitDirectionChoice_ = 0;
        void roadSignalPopup();
        void loadLaneDemo();
        int turnRoad_ = -1, turnDirection_ = 0, turnLane_ = 1, turnDraftNode_ = -1, turnDraftRoad_ = -1, turnDraftDirection_ = -1, turnDraftLane_ = -1;
        struct ExitDraft
        {
            int node = -1, road = -1, direction = 0;
            std::array<char, 256> lanes{};
            std::map<int, int> priorities;
        };
        std::vector<ExitDraft> turnExits_;
        std::string turnError_;
        std::vector<int> highlightedExitNodes_;
        int signalRoad_ = -1;
        std::map<int, int> normalGroupChoices_;
        int signalTimerCount_ = 1, signalFirstEnd_ = 1, signalSecondEnd_ = 2;
        int signalDraftRoad_ = -1, signalDraftNode_ = -1;
        int nodePopupTab_ = -1;
        bool placingRoadSignal_ = false;
        bool validateRun();
        bool validationNotice_ = false, validationBlocking_ = false, laneExitsReady_ = false;
        std::vector<std::string> validationIssues_;
        NodeGraph graph_;
        int selectedNode_ = -1, connectionFrom_ = -1;
        bool severing_ = false;
        std::vector<int> pathNodes_;
        std::vector<double> nodeSpawnClocks_;
        std::vector<int> laneOriginNodes_;
        bool splittingRoad_ = false;
        bool drawingRoad_ = false;
        int newRoadType_ = 2, newRoadLanes_ = 2;
        std::vector<Vec2> roadDraft_;
        std::vector<double> roadDraftWidths_;
        float nextPointWidth_ = 3.5f;
        float mapZoom_ = 1;
        Vec2 mapPan_;
        std::mt19937 spawnNodeRandom_{42};
        Map source_;
        Simulation simulation_;
        std::unique_ptr<SumoBackend> sumo_;
        RoutingSettings routing_;
        TrafficFlowSettings flow_{true, true, .4, .15};
        StuckVehicleSettings stuckVehicleSettings_ = defaultRLStuckVehicleSettings();
        GridlockEscapeSettings gridlockEscape_{false, 15, 3, 1.5};
        double sectionBegin_ = 10, sectionEnd_ = 30, openingBegin_ = 40, openingEnd_ = 55;
        int sectionDirection_ = 0, sectionLane_ = 0;
        bool sectionEnter_ = false, sectionExit_ = false;
        TrafficRecoverySettings trafficRecoverySettings_;
        UrbanTrafficSettings urbanTraffic_;
        TugSettings tugSettings_;
        TurnNegotiationSettings turnNegotiation_;
        std::array<VehicleProfile, vehicleKindCount> profiles_ = defaultProfiles();
        std::array<float, vehicleKindCount> spawnMix_{};
        bool spawnMixDirty_ = false;
        std::vector<TrafficLight> lights_;
        std::vector<DirectedLane> lanes_;
        float laneWidth_ = 3.5f;
        float laneSpeed_ = 8;
        char laneFile_[1024] = "examples/custom.nodes";
        int selectedKind_ = 2, selectedLight_ = 0;
        double metersPerPixel_ = 0.5;
        float stopLineLength_ = 10;
        int maximumVehicles_ = 100;
        bool showClearance_ = false, placeLight_ = false, verticalLine_ = true;
        bool running_ = false, automatic_ = true, routes_ = false;
        float timeScale_ = 1;
        double accumulator_ = 0, elapsed_ = 0;
        double planningTimeToExclude_ = 0;
        StepBatch stepBatch_;
        int clockMode_ = 0;
        float manualStepSeconds_ = 1;
        int seed_ = 42;
        int collisionWorkers_ = static_cast<int>(Simulation::maximumCollisionWorkers());
        bool includeCompletedStops_ = true;
        std::uint64_t selected_ = 0, spawned_ = 0;
        char mapPath_[1024] = "examples/annotated-map.png";
        std::string status_;
        int editorMode_ = 0, newWidth_ = 256, newHeight_ = 192;
        float brushWidth_ = 8;
        bool linePending_ = false, strokeActive_ = false, mapDirty_ = false;
        Vec2 lineStart_, lastStroke_;
        int linkedStage_ = 0, linkedLight_ = -1;
        Vec2 pendingStopA_, pendingStopB_;
        char savePath_[1024] = "examples/custom-map.png";
    };
}
