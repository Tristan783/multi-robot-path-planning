#pragma once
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
};

}  // namespace mapf
