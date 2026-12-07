#pragma once
#include <optional>
#include <vector>
#include "core/DistanceCache.hpp"
#include "core/Grid.hpp"
#include "core/Types.hpp"
#include "planning/ReservationTable.hpp"

namespace mapf {

std::optional<Path> spaceTimeAStar(const Grid& grid,
                                   Cell start,
                                   Cell goal,
                                   const ReservationTable& reservations,
                                   Time maxTime);

struct Waypoint {
    Cell cell;
    const std::vector<DistanceCache::Dist>* field = nullptr;
};

std::optional<Path> spaceTimeAStarTour(const Grid& grid,
                                       Cell start,
                                       const std::vector<Waypoint>& waypoints,
                                       const ReservationTable& reservations,
                                       Time maxTime);

int manhattan(Cell a, Cell b);

}
