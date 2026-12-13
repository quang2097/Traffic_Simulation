#include "traffic/NodeGraph.hpp"
#include "traffic/Geometry.hpp"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace traffic
{
    int connectedSignalJunction(const NodeGraph &graph, const TrafficLight &light)
    {
        int start = light.anchorNode;
        if (start < 0 || start >= static_cast<int>(graph.nodes.size()))
        {
            double nearest = 2;
            for (std::size_t n = 0; n < graph.nodes.size(); ++n)
            {
                double d = length(graph.nodes[n].position - (light.a + light.b) * .5);
                if (d < nearest)
                {
                    nearest = d;
                    start = static_cast<int>(n);
                }
            }
        }
        if (start < 0 || start >= static_cast<int>(graph.nodes.size()))
            return -1;
        std::vector<int> degree(graph.nodes.size(), 0);
        for (const auto &road : graph.connections)
        {
            ++degree[road.from];
            ++degree[road.to];
        }
        auto junction = [&](int n)
        { return degree[n] >= 3 || graph.nodes[n].openRadius > 0 || graph.nodes[n].internalRadius > 0; };
        int shared = graph.junctionAt(start);
        if (junction(shared))
            return shared;
        std::vector<int> queue{start};
        std::vector<bool> visited(graph.nodes.size(), false);
        visited[start] = true;
        auto forward = light.controlledDirection();
        for (std::size_t at = 0; at < queue.size(); ++at)
        {
            int n = queue[at];
            if (n != start && junction(n))
                return n;
            for (const auto &road : graph.connections)
            {
                int next = road.from == n ? road.to : road.roadType == 2 && road.to == n ? road.from
                                                                                         : -1;
                if (next < 0 || visited[next])
                    continue;
                auto delta = graph.nodes[next].position - graph.nodes[n].position;
                if (n == start && delta.x * forward.x + delta.y * forward.y <= 1e-9)
                    continue;
                visited[next] = true;
                queue.push_back(next);
            }
        }
        return -1;
    }
    Vec2 TrafficLight::controlledDirection() const
    {
        Vec2 d = outDirection;
        if (length(d) < 1e-9)
            d = {b.y - a.y, a.x - b.x};
        return d * (1 / std::max(1e-9, length(d)));
    }
    bool TrafficLight::controlsDirection(Vec2 travel) const
    {
        auto d = controlledDirection();
        // Direction must be independent of step length: collision clipping can
        // produce sub-nanometre steps, which must not creep through a red light.
        return d.x * travel.x + d.y * travel.y > 1e-9 * length(travel);
    }
    bool TrafficLight::controlsMovement(Vec2 from, Vec2 to) const
    {
        auto d = controlledDirection();
        auto offset = from - (a + b) * .5;
        // A stop line governs the approaching front, never a departing vehicle's
        // rear sweep. This matters when an IN vehicle curves away beside the line.
        return offset.x * d.x + offset.y * d.y <= 1e-8 && controlsDirection(to - from);
    }
    bool TrafficLight::isClearingStopLine(const Footprint &body) const
    {
        auto polygon = corners(body);
        if (!geometry::intersectsLine(polygon, a, b))
            return false;
        // A collision-limited step can stop within the line-contact tolerance.
        // Only actual penetration, not that near-contact, grants clearance on red.
        auto beyond = controlledDirection() * 1e-6;
        return geometry::intersectsLine(polygon, a + beyond, b + beyond);
    }
    RoadSignalGeometry roadSignalAtNode(const NodeGraph &graph, int road, int node)
    {
        const auto &r = graph.connections.at(road);
        int direction = r.to == node ? 0 : r.from == node && r.roadType == 2 ? 1
                                                                             : -1;
        if (direction < 0)
            throw std::invalid_argument("Select a road arriving at this node");
        auto compiled = compileRoads(graph);
        Vec2 forward{};
        int count = 0;
        for (const auto &lane : compiled.lanes)
            if (lane.roadGroup == road && lane.travelDirection == direction)
            {
                auto d = lane.points.back() - lane.points[lane.points.size() - 2];
                forward = forward + d * (1 / std::max(1e-9, length(d)));
                ++count;
            }
        if (!count)
            throw std::invalid_argument("This carriageway has no lanes");
        forward = forward * (1 / std::max(1e-9, length(forward)));
        Vec2 side{-forward.y, forward.x}, base = graph.nodes.at(node).position;
        double low = 1e100, high = -1e100, along = 0;
        for (const auto &lane : compiled.lanes)
            if (lane.roadGroup == road && lane.travelDirection == direction)
            {
                auto p = lane.points.back() - base;
                double offset = p.x * side.x + p.y * side.y;
                double width = lane.pointWidths.empty() ? lane.width : lane.pointWidths.back();
                low = std::min(low, offset - width * .5);
                high = std::max(high, offset + width * .5);
                along += p.x * forward.x + p.y * forward.y;
            }
        base = base + forward * (along / count);
        return {base + side * low, base + side * high, forward};
    }
    RoadSignalGeometry roadSignalLaneRange(const NodeGraph &graph, int road, int node, int firstLane, int lastLane)
    {
        auto line = roadSignalAtNode(graph, road, node);
        int direction = graph.connections.at(road).to == node ? 0 : 1;
        int count = graph.directionalLaneCount(road, direction);
        if (firstLane < 1 || lastLane < firstLane || lastLane > count)
            throw std::invalid_argument("Choose a non-empty lane range within this approach");
        auto base = (line.a + line.b) * .5;
        Vec2 side{-line.outDirection.y, line.outDirection.x};
        double low = 1e100, high = -1e100;
        for (const auto &lane : compileRoads(graph).lanes)
            if (lane.roadGroup == road && lane.travelDirection == direction && lane.roadLane + 1 >= firstLane && lane.roadLane + 1 <= lastLane)
            {
                auto p = lane.points.back() - base;
                double offset = p.x * side.x + p.y * side.y;
                double width = lane.pointWidths.empty() ? lane.width : lane.pointWidths.back();
                low = std::min(low, offset - width * .5);
                high = std::max(high, offset + width * .5);
            }
        return {base + side * low, base + side * high, line.outDirection};
    }
    std::vector<TrafficLight> roadSignalTimers(const NodeGraph &graph, const std::vector<TrafficLight> &lights, int road, int node, const std::vector<int> &laneEnds)
    {
        auto geometry = roadSignalAtNode(graph, road, node);
        int direction = graph.connections.at(road).to == node ? 0 : 1, count = graph.directionalLaneCount(road, direction), previous = 0;
        if (laneEnds.empty() || laneEnds.size() > 3 || laneEnds.back() != count)
            throw std::invalid_argument("Use 1-3 timers covering every lane");
        for (int end : laneEnds)
        {
            if (end <= previous || end > count)
                throw std::invalid_argument("Timer lane groups must be consecutive and non-empty");
            previous = end;
        }
        std::vector<TrafficLight> retained, old;
        for (const auto &light : lights)
        {
            bool matching = light.anchorNode == node && (light.signalRoad == road || (light.signalRoad < 0 && length(light.controlledDirection() - geometry.outDirection) < .1));
            (matching ? old : retained).push_back(light);
        }
        std::stable_sort(old.begin(), old.end(), [](const auto &a, const auto &b)
                         { return a.firstLane < b.firstLane; });
        previous = 0;
        for (std::size_t i = 0; i < laneEnds.size(); ++i)
        {
            TrafficLight light = i < old.size() ? old[i] : TrafficLight{};
            if (i >= old.size() && !old.empty())
            {
                light.greenSeconds = old[0].greenSeconds;
                light.yellowSeconds = old[0].yellowSeconds;
                light.redSeconds = old[0].redSeconds;
                light.offsetSeconds = old[0].offsetSeconds;
            }
            auto line = roadSignalLaneRange(graph, road, node, previous + 1, laneEnds[i]);
            light.a = line.a;
            light.b = line.b;
            light.outDirection = line.outDirection;
            light.anchorNode = node;
            light.signalRoad = road;
            light.firstLane = previous + 1;
            light.lastLane = laneEnds[i];
            retained.push_back(light);
            previous = laneEnds[i];
        }
        return retained;
    }
    bool fitRoadSignals(const NodeGraph &graph, std::vector<TrafficLight> &lights)
    {
        if (graph.connections.empty())
            return false;
        bool changed = false;
        for (auto &light : lights)
        {
            if (light.anchorNode < 0 || light.anchorNode >= static_cast<int>(graph.nodes.size()))
                continue;
            int road = light.signalRoad;
            if (road < 0)
            {
                // Older road-mounted lights have an anchor and direction but no road
                // identity. Only migrate an unambiguous, aligned stop-line match.
                int match = -1;
                for (std::size_t r = 0; r < graph.connections.size(); ++r)
                {
                    const auto &edge = graph.connections[r];
                    if (edge.to != light.anchorNode && !(edge.roadType == 2 && edge.from == light.anchorNode))
                        continue;
                    auto line = roadSignalAtNode(graph, static_cast<int>(r), light.anchorNode);
                    if (length(line.outDirection - light.controlledDirection()) > .1)
                        continue;
                    auto delta = (line.a + line.b - light.a - light.b) * .5;
                    if (std::abs(delta.x * line.outDirection.x + delta.y * line.outDirection.y) > 2)
                        continue;
                    auto side = line.b - line.a;
                    side = side * (1 / std::max(1e-9, length(side)));
                    if (std::abs(delta.x * side.x + delta.y * side.y) > (length(light.b - light.a) + length(line.b - line.a)) * .5)
                        continue;
                    if (match >= 0)
                    {
                        match = -2;
                        break;
                    }
                    match = static_cast<int>(r);
                }
                if (match < 0)
                    continue;
                road = match;
            }
            if (road >= static_cast<int>(graph.connections.size()))
                continue;
            const auto &edge = graph.connections[road];
            int direction = edge.to == light.anchorNode ? 0 : edge.roadType == 2 && edge.from == light.anchorNode ? 1
                                                                                                                  : -1;
            if (direction < 0)
                continue;
            int first = light.signalRoad < 0 ? 1 : light.firstLane, last = light.signalRoad < 0 ? graph.directionalLaneCount(road, direction) : light.lastLane;
            if (first < 1 || last < first || last > graph.directionalLaneCount(road, direction))
                continue;
            auto line = roadSignalLaneRange(graph, road, light.anchorNode, first, last);
            if (light.signalRoad != road || length(light.a - line.a) + length(light.b - line.b) + length(light.controlledDirection() - line.outDirection) > 1e-8)
            {
                light.signalRoad = road;
                light.firstLane = first;
                light.lastLane = last;
                light.a = line.a;
                light.b = line.b;
                light.outDirection = line.outDirection;
                changed = true;
            }
        }
        return changed;
    }
}
