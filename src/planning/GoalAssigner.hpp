#pragma once
#include <vector>
#include "core/DistanceCache.hpp"
#include "core/World.hpp"

namespace mapf {

struct Itinerary {
    RobotId robot = 0;
    std::vector<GoalId> goals;
    int estimatedLength = 0;
};

struct AssignOptions {
    const std::vector<Itinerary>* warmStart = nullptr;
    double timeBudgetMs = 0.0;        // 0 = illimité, > 0 = borne anytime sur improveOnce
    bool prioritizeBottleneck = true; // tester d'abord les robots au makespan courant
};

class GoalAssigner {
public:
    virtual ~GoalAssigner() = default;

    std::vector<Itinerary> assign(const World& world,
                                  const DistanceCache& cache) {
        return assign(world, cache, AssignOptions{});
    }

    virtual std::vector<Itinerary> assign(const World& world,
                                          const DistanceCache& cache,
                                          const AssignOptions& options) = 0;
};

class GreedyAssigner : public GoalAssigner {
public:
    using GoalAssigner::assign;

    std::vector<Itinerary> assign(const World& world,
                                  const DistanceCache& cache,
                                  const AssignOptions& options) override;
};

}  // namespace mapf
