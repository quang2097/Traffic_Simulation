#include "traffic/NodeGraph.hpp"
#include "traffic/SimulationResults.hpp"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <sstream>
#include <stdexcept>

using namespace traffic;
namespace
{
    void require(bool ok, const char *message) { if (!ok) throw std::runtime_error(message); }
    NodeGraph network(bool remove)
    {
        NodeGraph graph;
        graph.explicitDestinations = true;
        for (Vec2 point : {Vec2{15, 40}, Vec2{100, 40}, Vec2{185, 40}}) graph.addNode(point);
        for (auto &node : graph.nodes) node.spawn = node.destination = true;
        graph.nodes[1].removeArrivingVehicles = remove;
        graph.connect(0, 1, 5, 8);
        graph.connect(1, 2, 5, 8);
        for (auto &road : graph.connections) { road.roadType = 2; road.laneCount = 2; }
        return graph;
    }
    Simulation scene(const NodeGraph &graph)
    {
        Simulation sim(Map(200, 80, std::vector<Tile>(16000, Tile::Road)), 42);
        sim.setCollisionWorkers(1);
        sim.setStuckVehicleSettings({false, 30, false, 60});
        sim.setTrafficRecoverySettings({false, 1, 25});
        sim.setLanes(graph.lanes());
        for (int kind = 0; kind < vehicleKindCount; ++kind)
        {
            auto profile = defaultProfiles()[kind];
            profile.length.stdDev = profile.width.stdDev = 0;
            profile.motion.speedMean = 5;
            profile.motion.speedStdDev = profile.motion.accelerationStdDev = 0;
            sim.setProfile(static_cast<VehicleKind>(kind), profile);
        }
        return sim;
    }
    int lane(const Simulation &sim, int from, int to, int number = 0)
    {
        for (std::size_t i = 0; i < sim.lanes().size(); ++i)
            if (sim.lanes()[i].sourceNode == from && sim.lanes()[i].destinationNode == to && sim.lanes()[i].roadLane == number)
                return static_cast<int>(i);
        throw std::runtime_error("Missing physical lane");
    }
    void finish(Simulation &sim)
    {
        for (int i = 0; i < 1200 && !sim.entities().empty(); ++i) sim.tick(.1);
        require(sim.entities().empty() && sim.completed() == 1, "Arrival was not removed exactly once");
        require(!sim.manuallyCompleted() && !sim.completedOnGreen() && !sim.removedStuckVehicles(), "Destination arrival used a different deletion policy");
        require(!sim.physicalCollisionEvents(), "Arrival caused a physical collision");
        sim.tick(1);
        require(sim.completed() == 1, "Arrival was counted twice");
    }
    void routingAndArrivals()
    {
        auto graph = network(false);
        auto old = scene(graph);
        require(old.spawnOnLane(lane(old, 0, 1), VehicleKind::Car, lane(old, 1, 2)), "Ordinary destinations must retain through routes");
        graph.setLaneTurnRule(0, {0, 0, {{2, {0, 1}}}});
        graph.nodes[1].removeArrivingVehicles = true;
        require(graph.missingLaneExits().empty(), "Removal destination still requires manual lane exits");
        auto terminal = scene(graph);
        require(graph.connections[0].laneTurns.size() == 1, "Compiling removal discarded optional exit assignments");
        require(!terminal.spawnOnLane(lane(terminal, 0, 1), VehicleKind::Car, lane(terminal, 1, 2)), "A route continued through a removal destination");
        for (int origin : {0, 2}) for (int number : {0, 1}) for (int kind = 0; kind < vehicleKindCount; ++kind)
        {
            auto sim = scene(graph);
            const int incoming = lane(sim, origin, 1, number);
            require(sim.lanes()[incoming].removeVehiclesAtEnd && sim.lanes()[incoming].successors.empty(), "An incoming lane bypasses removal");
            require(std::abs(sim.lanes()[incoming].points.back().x - graph.nodes[1].position.x) < 1e-9, "Removal happens at a junction setback instead of the destination");
            require(sim.spawnOnLane(incoming, static_cast<VehicleKind>(kind)), "An incoming lane needs a manually drawn connection");
            finish(sim);
        }
        auto departing = scene(graph);
        require(departing.spawnOnLane(lane(departing, 1, 2), VehicleKind::Car), "A removal destination cannot also spawn departing vehicles");
        departing.tick(1);
        require(departing.completed() == 0 && !departing.entities().empty(), "A departing vehicle was removed at its source");
        finish(departing);
        auto legacy = graph;
        for (auto &road : legacy.connections) { road.roadType = 0; road.laneCount = 1; road.laneTurns.clear(); }
        require(legacy.lanes().front().removeVehiclesAtEnd && legacy.lanes().front().successors.empty(), "Centerline roads ignore arrival removal");
    }
    void signalsAndStatistics()
    {
        auto sim = scene(network(true));
        TrafficLight light;
        light.a = {75, 20}; light.b = {75, 60}; light.outDirection = {1, 0};
        light.greenSeconds = light.yellowSeconds = 1; light.redSeconds = 1000; light.offsetSeconds = 2;
        sim.setTrafficLights({light});
        require(sim.spawnOnLane(lane(sim, 0, 1), VehicleKind::Car), "Signal fixture could not spawn");
        sim.tick(10); sim.tick(10);
        require(!sim.completed() && sim.entities().size() == 1 && sim.entities().front().center.x < 75, "Removal bypassed an upstream red light");
        const double stopped = sim.entities().front().stoppedSeconds;
        require(stopped > 1, "Red-light waiting was not recorded");
        sim.setTrafficLights({});
        finish(sim);
        require(sim.stopStatistics().vehicles == 1 && sim.stopStatistics().totalSeconds >= stopped, "Arrival lost its stopped-time statistics");
        const auto result = captureSimulationResult(sim, {});
        const auto column = std::find(result.columns.begin(), result.columns.end(), "destination_completed_trips");
        require(column != result.columns.end() && result.values[column - result.columns.begin()] == "1", "Arrival was not exported as a destination completion");
    }
    void isolatedDestinationAndSplitLanes()
    {
        NodeGraph graph;
        graph.explicitDestinations = true;
        for (Vec2 point : {Vec2{15, 40}, Vec2{80, 40}, Vec2{90, 40}}) graph.addNode(point);
        graph.nodes[0].spawn = true;
        graph.nodes[1].openRadius = 30;
        graph.nodes[2].destination = graph.nodes[2].removeArrivingVehicles = true;
        graph.connect(0, 1, 5, 8); graph.connections[0].roadType = 1;
        require(graph.missingLaneExits().empty(), "An isolated removal destination still requires hand-drawn junction exits");
        auto sim = scene(graph);
        require(sim.spawnOnLane(lane(sim, 0, 1)), "Automatic destination link inside an open junction is missing");
        finish(sim);
        graph.nodes[2].removeArrivingVehicles = false;
        require(!graph.missingLaneExits().empty(), "Ordinary junction exit requirements changed without opting in");

        DirectedLane road;
        road.points = {{15, 40}, {90, 40}, {185, 40}}; road.width = 5;
        road.destination = road.removeVehiclesAtEnd = true;
        DirectedLane branch; branch.points = {{90, 40}, {90, 65}}; branch.width = 5; branch.entry = false;
        Simulation split(Map(200, 80, std::vector<Tile>(16000, Tile::Road)), 42);
        split.setLanes({road, branch});
        require(split.lanes().size() == 3 && !split.lanes()[0].removeVehiclesAtEnd && split.lanes()[1].removeVehiclesAtEnd, "A shared-vertex split moved removal to an intermediate node");
        require(!split.lanes()[0].successors.empty() && split.lanes()[1].successors.empty(), "Removal closed an intermediate branch or reopened the destination");
    }
    void persistence()
    {
        std::stringstream oldNodes;
        network(false).save(oldNodes);
        require(oldNodes.str().find("TRAFFIC_NODES 11 ") == 0, "Unchanged scenarios unnecessarily require a new node format");
        require(!NodeGraph::load(oldNodes).nodes[1].removeArrivingVehicles, "Older networks enabled removal");
        std::stringstream newNodes;
        network(true).save(newNodes);
        require(newNodes.str().find("TRAFFIC_NODES 12 ") == 0, "Removal setting was not versioned");
        auto graph = NodeGraph::load(newNodes);
        require(graph.nodes[1].removeArrivingVehicles && graph.missingLaneExits().empty(), "Node round trip lost optional exits or removal");
        const auto file = std::filesystem::temp_directory_path() / ("arrival-removal-" + std::to_string(std::chrono::steady_clock::now().time_since_epoch().count()) + ".lanes");
        auto sim = scene(graph);
        sim.saveLanes(file.string());
        Simulation restored(sim.map(), 42);
        restored.loadLanes(file.string());
        require(restored.lanes()[lane(restored, 0, 1)].removeVehiclesAtEnd, "Lane snapshots lost removal");
        auto imported = NodeGraph::fromLanes(restored.lanes());
        require(std::any_of(imported.nodes.begin(), imported.nodes.end(), [](const auto &node) { return node.removeArrivingVehicles && node.destination; }), "Lane import lost the node checkbox");
        require(restored.spawnOnLane(lane(restored, 0, 1)), "Restored destination requires exits");
        finish(restored);
        auto old = scene(network(false));
        old.saveLanes(file.string());
        std::ifstream input(file);
        std::string magic; int version;
        input >> magic >> version; input.close();
        require(version == 9, "Unchanged scenarios unnecessarily require a new lane format");
        Simulation legacy(old.map(), 42); legacy.loadLanes(file.string());
        require(!legacy.lanes()[lane(legacy, 0, 1)].removeVehiclesAtEnd, "Older lane snapshots enabled removal");
        std::filesystem::remove(file);
        auto invalid = graph;
        invalid.nodes[1].destination = false;
        bool rejected = false;
        try { std::stringstream output; invalid.save(output); } catch (const std::invalid_argument &) { rejected = true; }
        require(rejected, "A non-destination was saved with arrival removal enabled");
    }
}
int main()
{
    try
    {
        routingAndArrivals(); signalsAndStatistics(); isolatedDestinationAndSplitLanes(); persistence();
        std::cout << "Destination removal: all vehicle classes, both directions, optional exits, departures, red signals, accounting and compatible persistence passed\n";
        return 0;
    }
    catch (const std::exception &error) { std::cerr << error.what() << '\n'; return 1; }
}
