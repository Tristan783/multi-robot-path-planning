#pragma once
#include "planning/Planner.hpp"

namespace mapf {

class PrioritizedPlanner : public Planner {
public:
    explicit PrioritizedPlanner(bool verbose = false) : verbose_(verbose) {}

    void setVerbose(bool v) { verbose_ = v; }

    std::vector<Path> plan(const World& world,
                           const std::vector<Itinerary>& itineraries,
                           const DistanceCache& cache) override;

    std::optional<std::vector<Path>> replanSubset(
        const World& world,
        const std::vector<Itinerary>& itineraries,
        const DistanceCache& cache,
        const std::vector<Path>& existingPlans,
        const std::vector<RobotId>& dirtyRobots,
        Time currentTime) override;

private:
    bool verbose_ = false;
};

}  // namespace mapf
