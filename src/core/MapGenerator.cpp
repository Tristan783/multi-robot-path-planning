#include "core/MapGenerator.hpp"
#include <algorithm>
#include <array>
#include <random>
#include <vector>

namespace mapf {

namespace {

void generateRandomObstacles(Grid& grid, int wallPercent, std::mt19937& rng) {
    const int w = grid.width();
    const int h = grid.height();
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            if (static_cast<int>(rng() % 100) < wallPercent) {
                grid.setBlocked({x, y}, true);
            }
        }
    }
}

void generateWarehouse(Grid& grid, int wallPercent, std::mt19937& rng) {
    const int w = grid.width();
    const int h = grid.height();
    // Allées horizontales toutes les 3 lignes, rayonnages par blocs de 5 colonnes
    for (int y = 2; y + 2 < h; y += 3) {
        for (int x = 2; x + 2 < w; ++x) {
            if ((x - 2) % 7 < 5) {
                grid.setBlocked({x, y}, true);
            }
        }
    }
    // Quelques piliers aléatoires si densité élevée
    const int extraPct = std::max(0, wallPercent - 25) / 3;
    if (extraPct > 0) {
        for (int y = 1; y + 1 < h; ++y) {
            for (int x = 1; x + 1 < w; ++x) {
                if (!grid.isBlocked({x, y}) && static_cast<int>(rng() % 100) < extraPct) {
                    grid.setBlocked({x, y}, true);
                }
            }
        }
    }
}

void generateMaze(Grid& grid, int wallPercent, std::mt19937& rng) {
    const int w = grid.width();
    const int h = grid.height();
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            grid.setBlocked({x, y}, true);
        }
    }

    auto carve = [&](int x, int y) {
        if (grid.inBounds({x, y})) grid.setBlocked({x, y}, false);
    };

    const int startX = (w > 2) ? 1 : 0;
    const int startY = (h > 2) ? 1 : 0;
    carve(startX, startY);

    std::vector<Cell> stack;
    stack.push_back({startX, startY});

    const std::array<Cell, 4> dirs{{{2, 0}, {-2, 0}, {0, 2}, {0, -2}}};
    while (!stack.empty()) {
        const Cell cur = stack.back();
        std::array<int, 4> order{0, 1, 2, 3};
        std::shuffle(order.begin(), order.end(), rng);

        bool carved = false;
        for (int d : order) {
            const Cell next{cur.x + dirs[d].x, cur.y + dirs[d].y};
            if (next.x > 0 && next.x < w - 1 && next.y > 0 && next.y < h - 1 &&
                grid.isBlocked(next)) {
                carve(cur.x + dirs[d].x / 2, cur.y + dirs[d].y / 2);
                carve(next.x, next.y);
                stack.push_back(next);
                carved = true;
                break;
            }
        }
        if (!carved) stack.pop_back();
    }

    // Ouvrir quelques boucles pour permettre aux robots de se croiser
    const int openPct = std::clamp(35 - wallPercent / 2, 4, 28);
    for (int y = 1; y + 1 < h; ++y) {
        for (int x = 1; x + 1 < w; ++x) {
            if (!grid.isBlocked({x, y})) continue;
            const bool hOpen = !grid.isBlocked({x - 1, y}) && !grid.isBlocked({x + 1, y});
            const bool vOpen = !grid.isBlocked({x, y - 1}) && !grid.isBlocked({x, y + 1});
            if ((hOpen || vOpen) && static_cast<int>(rng() % 100) < openPct) {
                carve(x, y);
            }
        }
    }
}

void generateRooms(Grid& grid, int wallPercent, std::mt19937& rng) {
    const int w = grid.width();
    const int h = grid.height();
    const int midX = w / 2;
    const int midY = h / 2;

    for (int y = 0; y < h; ++y) grid.setBlocked({midX, y}, true);
    for (int x = 0; x < w; ++x) grid.setBlocked({x, midY}, true);

    // 4 portes entre les 4 salles
    auto openDoor = [&](int x, int y) {
        if (grid.inBounds({x, y})) grid.setBlocked({x, y}, false);
    };
    openDoor(midX, std::max(1, h / 4));
    openDoor(midX, std::min(h - 2, (3 * h) / 4));
    openDoor(std::max(1, w / 4), midY);
    openDoor(std::min(w - 2, (3 * w) / 4), midY);

    // Obstacles légers à l'intérieur des salles selon wallPercent
    const int innerPct = std::max(0, wallPercent - 5) / 2;
    if (innerPct > 0) {
        for (int y = 1; y + 1 < h; ++y) {
            for (int x = 1; x + 1 < w; ++x) {
                if (std::abs(x - midX) <= 1 || std::abs(y - midY) <= 1) continue;
                if (static_cast<int>(rng() % 100) < innerPct) {
                    grid.setBlocked({x, y}, true);
                }
            }
        }
    }
}

}  // namespace

void generateMap(World& world, const GeneratorParams& params) {
    const int w = std::clamp(params.width, 6, 140);
    const int h = std::clamp(params.height, 6, 100);
    const int wallPct = std::clamp(params.wallPercent, 0, 50);

    world.resize(w, h);
    std::mt19937 rng(params.seed);

    switch (params.style) {
        case MapStyle::RandomObstacles: generateRandomObstacles(world.grid(), wallPct, rng); break;
        case MapStyle::Warehouse:       generateWarehouse(world.grid(), wallPct, rng);       break;
        case MapStyle::Maze:            generateMaze(world.grid(), wallPct, rng);            break;
        case MapStyle::Rooms:           generateRooms(world.grid(), wallPct, rng);           break;
    }

    std::vector<Cell> freeCells;
    freeCells.reserve(static_cast<std::size_t>(w) * h);
    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            Cell c{x, y};
            if (!world.grid().isBlocked(c)) freeCells.push_back(c);
        }
    }

    std::shuffle(freeCells.begin(), freeCells.end(), rng);
    std::size_t cursor = 0;

    const int targetRobots = std::max(0, params.robotCount);
    for (int i = 0; i < targetRobots && cursor < freeCells.size(); ++i) {
        world.addRobot(freeCells[cursor++]);
    }

    const int targetGoals = std::max(0, params.goalCount);
    for (int i = 0; i < targetGoals && cursor < freeCells.size(); ++i) {
        world.addGoal(freeCells[cursor++], ANY_ROBOT);
    }
}

}  // namespace mapf
