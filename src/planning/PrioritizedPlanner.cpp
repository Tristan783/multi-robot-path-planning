#include "planning/PrioritizedPlanner.hpp"
#include "planning/AStar.hpp"
#include "planning/ReservationTable.hpp"
#include <algorithm>
#include <iostream>
#include <unordered_map>
#include <unordered_set>

namespace mapf {

namespace {

std::optional<Path> planTour(const World& world, const DistanceCache& cache,
                             Cell start, const std::vector<GoalId>& goals,
                             const ReservationTable& reservations, int estimated) {
    std::vector<Waypoint> waypoints;
    waypoints.reserve(goals.size());
    for (GoalId id : goals) {
        const Goal* g = world.findGoal(id);
        if (g != nullptr && !g->done) {
            waypoints.push_back({g->pos, cache.field(id)});
        }
    }

    const int margin = std::min(world.grid().cellCount(), std::max(64, estimated + 64));
    const Time horizon = reservations.latestTime() + estimated + margin;
    return spaceTimeAStarTour(world.grid(), start, waypoints, reservations, horizon);
}

std::vector<GoalId> activeGoalsFor(const World& world, const std::vector<GoalId>& goals) {
    std::vector<GoalId> active;
    active.reserve(goals.size());
    for (GoalId id : goals) {
        const Goal* g = world.findGoal(id);
        if (g != nullptr && !g->done) active.push_back(id);
    }
    return active;
}

int estimateRouteLength(const World& world, const DistanceCache& cache,
                        Cell start, const std::vector<GoalId>& goals) {
    int total = 0;
    Cell cur = start;
    for (GoalId id : goals) {
        const Goal* g = world.findGoal(id);
        if (g == nullptr || g->done) continue;
        const int d = cache.distance(id, cur, world.grid());
        if (d >= DistanceCache::INF) return DistanceCache::INF;
        total += d;
        cur = g->pos;
    }
    return total;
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
            const Robot* robot = world.findRobot(it.robot);
            if (robot == nullptr) continue;
            const Cell start = robot->pos;

            std::vector<GoalId> kept = activeGoalsFor(world, it.goals);
            std::optional<Path> path = planTour(world, cache, start, kept,
                                                reservations, it.estimatedLength);
            if (!path) {
                const std::vector<GoalId> original = kept;
                kept.clear();
                path = planTour(world, cache, start, kept, reservations, 0);
                for (GoalId id : original) {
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

            if (verbose_) {
                std::cout << "robot " << it.robot << " (estime " << it.estimatedLength
                          << ", reel " << path->size() - 1 << ") :";
                for (GoalId id : kept) std::cout << " " << id;
                if (kept.size() < it.goals.size())
                    std::cout << "  [" << it.goals.size() - kept.size() << " abandonne(s)]";
                std::cout << '\n';
            }
        }
        if (!restart) return result;
        if (verbose_) {
            std::cout << "robot bloque, on recommence la planification\n";
        }
    }
}

std::optional<std::vector<Path>> PrioritizedPlanner::replanSubset(
    const World& world,
    const std::vector<Itinerary>& itineraries,
    const DistanceCache& cache,
    const std::vector<Path>& existingPlans,
    const std::vector<RobotId>& dirtyRobots,
    Time currentTime) {
    if (world.robots().empty()) return std::vector<Path>{};

    const std::unordered_set<RobotId> dirtySet(dirtyRobots.begin(), dirtyRobots.end());
    RobotId maxId = -1;
    for (const Robot& r : world.robots()) maxId = std::max(maxId, r.id);

    std::vector<Path> result(static_cast<std::size_t>(maxId + 1));
    ReservationTable reservations;

    // 1. Conserver et réserver le suffixe des robots non-dirty.
    for (const Robot& r : world.robots()) {
        if (dirtySet.contains(r.id)) continue;

        Path suffix;
        const auto idx = static_cast<std::size_t>(r.id);
        if (idx < existingPlans.size() && !existingPlans[idx].empty()) {
            const Path& oldPath = existingPlans[idx];
            const std::size_t startStep = std::min<std::size_t>(
                static_cast<std::size_t>(std::max(0, currentTime)),
                oldPath.size() - 1);
            suffix.assign(oldPath.begin() + static_cast<std::ptrdiff_t>(startStep),
                          oldPath.end());
        } else {
            suffix.push_back(r.pos);
        }

        if (suffix.empty() || suffix[0] != r.pos) {
            return std::nullopt;
        }
        for (Cell c : suffix) {
            if (world.grid().isBlocked(c)) {
                return std::nullopt;
            }
        }

        result[idx] = std::move(suffix);
        reservations.reservePath(result[idx]);
    }

    // 2. Replanifier uniquement les robots dirty contre ces réservations.
    std::unordered_map<RobotId, const Itinerary*> byRobot;
    byRobot.reserve(itineraries.size());
    for (const Itinerary& it : itineraries) byRobot[it.robot] = &it;

    struct DirtyTask {
        const Robot* robot;
        std::vector<GoalId> goals;
        int estimated;
    };
    std::vector<DirtyTask> tasks;
    tasks.reserve(dirtySet.size());

    for (const Robot& r : world.robots()) {
        if (!dirtySet.contains(r.id)) continue;
        std::vector<GoalId> goals;
        if (const auto it = byRobot.find(r.id); it != byRobot.end()) {
            goals = activeGoalsFor(world, it->second->goals);
        }
        int est = estimateRouteLength(world, cache, r.pos, goals);
        if (est >= DistanceCache::INF) {
            est = world.grid().cellCount();
        }
        tasks.push_back({&r, std::move(goals), est});
    }

    std::stable_sort(tasks.begin(), tasks.end(),
                     [](const DirtyTask& a, const DirtyTask& b) {
                         return a.estimated > b.estimated;
                     });

    for (const DirtyTask& task : tasks) {
        std::optional<Path> path = planTour(world, cache, task.robot->pos,
                                            task.goals, reservations, task.estimated);
        if (!path) {
            return std::nullopt;  // escalade vers Niveau 2
        }
        result[static_cast<std::size_t>(task.robot->id)] = *path;
        reservations.reservePath(*path);
    }

    return result;
}

}  // namespace mapf
