#include "planning/AStar.hpp"
#include <algorithm>
#include <cstdlib>
#include <functional>
#include <queue>
#include <unordered_set>
#include <vector>

namespace mapf {

int manhattan(Cell a, Cell b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

std::optional<Path> spaceTimeAStar(const Grid& grid, Cell start, Cell goal,
                                   const ReservationTable& reservations, Time maxTime) {

    struct Node {
        Cell cell;
        Time time;
        int g;
        int f;
        std::size_t parent;
    };
    struct QueueEntry {
        int f;
        std::size_t node;
        bool operator>(const QueueEntry& other) const { return f > other.f; }
    };
    struct State {
        Cell cell;
        Time time;
        bool operator==(const State& other) const {
            return cell.x == other.cell.x && cell.y == other.cell.y && time == other.time;
        }
    };
    struct StateHash {
        std::size_t operator()(const State& state) const {
            std::size_t seed = std::hash<Time>{}(state.time);
            seed ^= std::hash<int>{}(state.cell.x) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            seed ^= std::hash<int>{}(state.cell.y) + 0x9e3779b9 + (seed << 6) + (seed >> 2);
            return seed;
        }
    };

    const std::size_t noParent = static_cast<std::size_t>(-1);
    std::vector<Node> nodes;
    std::priority_queue<QueueEntry, std::vector<QueueEntry>, std::greater<QueueEntry>> open;
    std::unordered_set<State, StateHash> visited;

    nodes.push_back({start, 0, 0, manhattan(start, goal), noParent});
    open.push({nodes.front().f, 0});
    visited.insert({start, 0});

    while (!open.empty()) {
        const std::size_t currentIndex = open.top().node;
        open.pop();
        const Node current = nodes[currentIndex];

        if (current.cell == goal) {
            bool canStay = true;
            for (Time future = current.time; future < maxTime; ++future) {
                if (!reservations.isVertexFree(goal, future + 1)) {
                    canStay = false;
                    break;
                }
            }
            if (canStay) {
                Path path;
                for (std::size_t index = currentIndex; index != noParent; index = nodes[index].parent)
                    path.push_back(nodes[index].cell);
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

            const State state{next, nextTime};
            if (!visited.insert(state).second)
                return;
            const int nextG = current.g + 1;
            const std::size_t nextIndex = nodes.size();
            nodes.push_back({next, nextTime, nextG,
                             nextG + manhattan(next, goal), currentIndex});
            open.push({nodes.back().f, nextIndex});
        };

        for (Cell next : grid.neighbors(current.cell)) {
            expand(next);
        }
        expand(current.cell);  // Wait in place.
    }
    return std::nullopt;
}

}  // namespace mapf
