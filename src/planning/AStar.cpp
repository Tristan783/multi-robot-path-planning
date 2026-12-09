#include "planning/AStar.hpp"
#include <algorithm>
#include <cstdint>
#include <cstdlib>
#include <queue>
#include <unordered_set>
#include <vector>

namespace mapf {

int manhattan(Cell a, Cell b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

std::optional<Path> spaceTimeAStar(const Grid& grid, Cell start, Cell goal,
                                   const ReservationTable& reservations, Time maxTime) {
    return spaceTimeAStarTour(grid, start, {Waypoint{goal}}, reservations, maxTime);
}

std::optional<Path> spaceTimeAStarTour(const Grid& grid, Cell start,
                                       const std::vector<Waypoint>& waypoints,
                                       const ReservationTable& reservations,
                                       Time maxTime) {
    struct Node {
        Cell cell;
        Time time;
        std::size_t leg;      // nombre de waypoints déjà visités
        std::size_t parent;
    };
    struct QueueEntry {
        int f;
        Time time;
        std::size_t node;
        // Plus petit f d'abord ; à égalité, le plus avancé dans le temps.
        bool operator<(const QueueEntry& o) const {
            return f != o.f ? f > o.f : time < o.time;
        }
    };

    const std::size_t count = waypoints.size();
    const std::size_t noParent = static_cast<std::size_t>(-1);

    // Distance (sans les autres robots) d'une case vers le waypoint i.
    auto distTo = [&](Cell c, std::size_t i) -> int {
        const Waypoint& w = waypoints[i];
        return w.field ? (*w.field)[grid.indexOf(c)] : manhattan(c, w.cell);
    };

    // remaining[i] = longueur des étapes qui suivent le waypoint i.
    std::vector<int> remaining(count, 0);
    for (std::size_t i = count; i-- > 1;)
        remaining[i - 1] = remaining[i] + distTo(waypoints[i - 1].cell, i);

    auto heuristic = [&](Cell c, std::size_t leg) {
        if (count == 0) return 0;
        if (leg == count) return distTo(c, count - 1);   // revenir s'y garer
        return distTo(c, leg) + remaining[leg];
    };
    // Valide les waypoints sur lesquels on se trouve.
    auto advance = [&](Cell c, std::size_t leg) {
        while (leg < count && c == waypoints[leg].cell) ++leg;
        return leg;
    };
    auto key = [&](Cell c, Time t, std::size_t leg) {
        std::uint64_t k = static_cast<std::uint64_t>(t) * grid.cellCount() + grid.indexOf(c);
        return k * (count + 1) + leg;
    };

    std::vector<Node> nodes;
    nodes.reserve(256);
    std::priority_queue<QueueEntry> open;
    std::unordered_set<std::uint64_t> visited;
    visited.reserve(256);

    const std::size_t startLeg = advance(start, 0);
    const int startH = heuristic(start, startLeg);
    if (startH >= DistanceCache::INF) {
        return std::nullopt;
    }
    nodes.push_back({start, 0, startLeg, noParent});
    open.push({startH, 0, 0});
    visited.insert(key(start, 0, startLeg));

    while (!open.empty()) {
        const std::size_t currentIndex = open.top().node;
        open.pop();
        const Node current = nodes[currentIndex];

        const bool onFinalCell = count == 0 || current.cell == waypoints.back().cell;
        if (current.leg == count && onFinalCell) {
            bool canStay = true;
            for (Time future = current.time + 1; future <= maxTime; ++future) {
                if (!reservations.isVertexFree(current.cell, future)) {
                    canStay = false;
                    break;
                }
            }
            if (canStay) {
                Path path;
                for (std::size_t i = currentIndex; i != noParent; i = nodes[i].parent)
                    path.push_back(nodes[i].cell);
                std::reverse(path.begin(), path.end());
                return path;
            }
        }

        if (current.time >= maxTime)
            continue;

        auto expand = [&](Cell next) {
            const Time nextTime = current.time + 1;
            if (!reservations.isVertexFree(next, nextTime) ||
                !reservations.isEdgeFree(current.cell, next, current.time))
                return;

            const std::size_t leg = advance(next, current.leg);
            const int h = heuristic(next, leg);
            if (h >= DistanceCache::INF) return;          // cul-de-sac
            if (!visited.insert(key(next, nextTime, leg)).second)
                return;
            nodes.push_back({next, nextTime, leg, currentIndex});
            open.push({nextTime + h, nextTime, nodes.size() - 1});
        };

        grid.forEachNeighbor(current.cell, expand);
        expand(current.cell);  // Wait in place.
    }
    return std::nullopt;
}

}  // namespace mapf
