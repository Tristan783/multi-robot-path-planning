#pragma once
#include <cstdint>
#include "core/World.hpp"

namespace mapf {

enum class MapStyle {
    RandomObstacles = 0,
    Warehouse       = 1,
    Maze            = 2,
    Rooms           = 3
};

struct GeneratorParams {
    int width       = 30;
    int height      = 20;
    int wallPercent = 18;
    int robotCount  = 4;
    int goalCount   = 15;
    MapStyle style  = MapStyle::RandomObstacles;
    std::uint32_t seed = 42;
};

void generateMap(World& world, const GeneratorParams& params);

}  // namespace mapf
