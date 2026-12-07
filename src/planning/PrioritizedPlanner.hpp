
#pragma once
#include "planning/Planner.hpp"

namespace mapf {

class PrioritizedPlanner : public Planner {
public:
    std::vector<Path> plan(const World& world,
                           const std::vector<Itinerary>& itineraries,
                           const DistanceCache& cache) override;
};

}  // namespace mapf
