#pragma once
#include <optional>
#include <vector>
#include "core/World.hpp"
#include "planning/GoalAssigner.hpp"

namespace mapf {

class Planner {
public:
    virtual ~Planner() = default;

    virtual std::vector<Path> plan(const World& world,
                                   const std::vector<Itinerary>& itineraries,
                                   const DistanceCache& cache) = 0;

    virtual std::optional<std::vector<Path>> replanSubset(
        const World& /*world*/,
        const std::vector<Itinerary>& /*itineraries*/,
        const DistanceCache& /*cache*/,
        const std::vector<Path>& /*existingPlans*/,
        const std::vector<RobotId>& /*dirtyRobots*/,
        Time /*currentTime*/) {
        return std::nullopt;
    }
};

}  // namespace mapf
