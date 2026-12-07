#include "planning/PrioritizedPlanner.hpp"
#include "planning/AStar.hpp"
#include "planning/ReservationTable.hpp"
#include <algorithm>
#include <iostream>
#include <unordered_set>

namespace mapf {

namespace {

std::optional<Path> planTour(const World& world, const DistanceCache& cache,
                             Cell start, const std::vector<GoalId>& goals,
                             const ReservationTable& reservations, int estimated) {
    std::vector<Waypoint> waypoints;
    for (GoalId id : goals)
        waypoints.push_back({world.findGoal(id)->pos, cache.field(id)});

    const Time horizon = reservations.latestTime() + estimated + world.grid().cellCount();
    return spaceTimeAStarTour(world.grid(), start, waypoints, reservations, horizon);
}

}  // namespace

std::vector<Path> PrioritizedPlanner::plan(const World& world,
                                           const std::vector<Itinerary>& itineraries,
                                           const DistanceCache& cache) {
    std::vector<Itinerary> order = itineraries;
    std::stable_sort(order.begin(), order.end(),
                     [](const Itinerary& a, const Itinerary& b) {
                         return a.estimatedLength > b.estimatedLength;
                     });

    RobotId maxId = -1;
    for (const Robot& robot : world.robots()) maxId = std::max(maxId, robot.id);

    std::unordered_set<RobotId> stuck;

    while (true) {
        std::vector<Path> result(static_cast<std::size_t>(maxId + 1));
        ReservationTable reservations;
        for (RobotId id : stuck) {
            result[id] = {world.findRobot(id)->pos};
            reservations.reservePath(result[id]);
        }

        bool restart = false;
        for (const Itinerary& it : order) {
            if (stuck.contains(it.robot)) continue;
            const Cell start = world.findRobot(it.robot)->pos;

            std::vector<GoalId> kept = it.goals;
            std::optional<Path> path = planTour(world, cache, start, kept,
                                                reservations, it.estimatedLength);
            if (!path) {
                kept.clear();
                path = planTour(world, cache, start, kept, reservations, 0);
                for (GoalId id : it.goals) {
                    kept.push_back(id);
                    auto longer = planTour(world, cache, start, kept,
                                           reservations, it.estimatedLength);
                    if (longer) path = std::move(longer);
                    else kept.pop_back();
                }
            }
            if (!path) {
                stuck.insert(it.robot);
                restart = true;
                break;
            }
            result[it.robot] = *path;
            reservations.reservePath(*path);

            std::cout << "robot " << it.robot << " (estime " << it.estimatedLength
                      << ", reel " << path->size() - 1 << ") :";
            for (GoalId id : kept) std::cout << " " << id;
            if (kept.size() < it.goals.size())
                std::cout << "  [" << it.goals.size() - kept.size() << " abandonne(s)]";
            std::cout << '\n';
        }
        if (!restart) return result;
        std::cout << "robot bloque, on recommence la planification\n";
    }
}

}  // namespace mapf
