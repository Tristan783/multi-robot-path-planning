#include "core/SceneIO.hpp"
#include "core/DistanceCache.hpp"
#include "core/MapGenerator.hpp"

#include <algorithm>
#include <cctype>
#include <filesystem>
#include <fstream>
#include <sstream>

namespace mapf {

namespace fs = std::filesystem;

namespace {

std::string trim(std::string s) {
    while (!s.empty() && (s.back() == '\r' || s.back() == '\n' ||
                          s.back() == ' ' || s.back() == '\t')) {
        s.pop_back();
    }
    std::size_t start = 0;
    while (start < s.size() && (s[start] == ' ' || s[start] == '\t')) {
        ++start;
    }
    return s.substr(start);
}

bool parsePresetHeader(const std::string& path, PresetInfo& info) {
    std::ifstream in(path);
    if (!in) return false;

    info = PresetInfo{};
    info.path = path;
    info.name = fs::path(path).stem().string();

    enum class Section { Header, Walls, Robots, Goals };
    Section sec = Section::Header;
    int wallRowsLeft = 0;
    std::string line;

    while (std::getline(in, line)) {
        line = trim(line);
        if (line.empty()) continue;

        if (sec == Section::Walls && wallRowsLeft > 0) {
            --wallRowsLeft;
            if (wallRowsLeft == 0) sec = Section::Header;
            continue;
        }

        if (line.rfind("name:", 0) == 0) {
            const std::string parsed = trim(line.substr(5));
            if (!parsed.empty()) info.name = parsed;
            continue;
        }
        if (line.rfind("size:", 0) == 0) {
            std::istringstream iss(line.substr(5));
            iss >> info.width >> info.height;
            continue;
        }
        if (line == "walls:") {
            sec = Section::Walls;
            wallRowsLeft = info.height;
            continue;
        }
        if (line == "robots:") {
            sec = Section::Robots;
            continue;
        }
        if (line == "goals:") {
            sec = Section::Goals;
            continue;
        }

        if (sec == Section::Robots) ++info.robots;
        else if (sec == Section::Goals) ++info.goals;
    }
    return info.width > 0 && info.height > 0;
}

}  // namespace

std::string resolvePresetsDir() {
    std::error_code ec;
    if (fs::exists("presets", ec) || fs::exists("src", ec)) {
        return "presets";
    }
    if (fs::exists("../presets", ec) || fs::exists("../src", ec)) {
        return "../presets";
    }
    return "presets";
}

std::string sanitizePresetFilename(const std::string& name) {
    std::string out;
    bool prevUnderscore = false;
    for (unsigned char ch : name) {
        if (std::isalnum(ch)) {
            out.push_back(static_cast<char>(std::tolower(ch)));
            prevUnderscore = false;
        } else if (ch == ' ' || ch == '-' || ch == '_') {
            if (!out.empty() && !prevUnderscore) {
                out.push_back('_');
                prevUnderscore = true;
            }
        }
    }
    while (!out.empty() && out.back() == '_') out.pop_back();
    if (out.empty()) out = "custom_preset";
    return out + ".mapf";
}

bool saveScene(const World& world,
               const std::string& path,
               const std::string& displayName) {
    std::error_code ec;
    const fs::path p(path);
    if (p.has_parent_path()) {
        fs::create_directories(p.parent_path(), ec);
    }

    std::ofstream out(path);
    if (!out) return false;

    const Grid& grid = world.grid();
    const std::string cleanName = displayName.empty() ? p.stem().string() : displayName;
    out << "name: " << cleanName << '\n';
    out << "size: " << grid.width() << ' ' << grid.height() << '\n';
    out << "walls:\n";
    for (int y = 0; y < grid.height(); ++y) {
        for (int x = 0; x < grid.width(); ++x) {
            out << (grid.isBlocked({x, y}) ? '#' : '.');
        }
        out << '\n';
    }
    out << "robots:\n";
    for (const Robot& r : world.robots()) {
        out << r.id << ' ' << r.pos.x << ' ' << r.pos.y << '\n';
    }
    out << "goals:\n";
    for (const Goal& g : world.goals()) {
        out << g.pos.x << ' ' << g.pos.y << ' ' << g.owner << '\n';
    }
    return static_cast<bool>(out);
}

bool loadScene(World& world,
               const std::string& path,
               std::string* outName) {
    std::ifstream in(path);
    if (!in) return false;

    std::string sceneName = fs::path(path).stem().string();
    int w = 0;
    int h = 0;
    std::vector<std::string> wallRows;
    struct RobotSpec { RobotId id; Cell pos; };
    struct GoalSpec  { Cell pos; RobotId owner; };
    std::vector<RobotSpec> robots;
    std::vector<GoalSpec> goals;

    enum class Section { Header, Walls, Robots, Goals };
    Section sec = Section::Header;
    std::string line;

    while (std::getline(in, line)) {
        line = trim(line);
        if (line.empty()) continue;

        if (sec == Section::Walls && static_cast<int>(wallRows.size()) < h) {
            wallRows.push_back(line);
            if (static_cast<int>(wallRows.size()) == h) {
                sec = Section::Header;
            }
            continue;
        }

        if (line.rfind("name:", 0) == 0) {
            const std::string parsed = trim(line.substr(5));
            if (!parsed.empty()) sceneName = parsed;
            continue;
        }
        if (line.rfind("size:", 0) == 0) {
            std::istringstream iss(line.substr(5));
            if (!(iss >> w >> h)) return false;
            continue;
        }
        if (line == "walls:") {
            sec = Section::Walls;
            wallRows.clear();
            continue;
        }
        if (line == "robots:") {
            sec = Section::Robots;
            continue;
        }
        if (line == "goals:") {
            sec = Section::Goals;
            continue;
        }

        std::istringstream iss(line);
        if (sec == Section::Robots) {
            RobotSpec rs{};
            if (iss >> rs.id >> rs.pos.x >> rs.pos.y) {
                robots.push_back(rs);
            }
        } else if (sec == Section::Goals) {
            GoalSpec gs{};
            if (iss >> gs.pos.x >> gs.pos.y >> gs.owner) {
                goals.push_back(gs);
            }
        }
    }

    if (w <= 0 || h <= 0 || w * h >= DistanceCache::INF) return false;
    if (static_cast<int>(wallRows.size()) != h) return false;

    world.resize(w, h);
    for (int y = 0; y < h; ++y) {
        const std::string& row = wallRows[static_cast<std::size_t>(y)];
        for (int x = 0; x < w && x < static_cast<int>(row.size()); ++x) {
            if (row[static_cast<std::size_t>(x)] == '#') {
                world.grid().setBlocked({x, y}, true);
            }
        }
    }
    for (const RobotSpec& rs : robots) {
        world.addRobotWithId(rs.id, rs.pos);
    }
    for (const GoalSpec& gs : goals) {
        world.addGoal(gs.pos, gs.owner);
    }
    if (outName != nullptr) *outName = sceneName;
    return true;
}

std::vector<PresetInfo> listPresets(const std::string& dir) {
    std::vector<PresetInfo> result;
    std::error_code ec;
    if (!fs::exists(dir, ec)) return result;

    for (const auto& entry : fs::directory_iterator(dir, ec)) {
        if (!entry.is_regular_file()) continue;
        if (entry.path().extension() != ".mapf") continue;
        PresetInfo info;
        if (parsePresetHeader(entry.path().string(), info)) {
            result.push_back(std::move(info));
        }
    }

    std::sort(result.begin(), result.end(), [](const PresetInfo& a, const PresetInfo& b) {
        return a.path < b.path;
    });
    return result;
}

void ensureDefaultPresets(const std::string& dir) {
    std::error_code ec;
    fs::create_directories(dir, ec);

    auto writeIfMissing = [&](const std::string& filename, auto&& buildFn, const std::string& title) {
        const fs::path p = fs::path(dir) / filename;
        if (fs::exists(p, ec)) return;
        World w(10, 10);
        buildFn(w);
        saveScene(w, p.string(), title);
    };

    // 1. Couloir étroit (4 robots inversés + 2 partagés)
    writeIfMissing("01_corridor_swap.mapf", [](World& w) {
        w.resize(24, 14);
        for (int y = 0; y < 14; ++y) {
            if (y != 7) w.grid().setBlocked({12, y}, true);
        }
        w.addRobot({5, 6});
        w.addRobot({5, 8});
        w.addRobot({18, 6});
        w.addRobot({18, 8});
        w.addGoal({19, 6}, 0);
        w.addGoal({19, 8}, 1);
        w.addGoal({4, 6}, 2);
        w.addGoal({4, 8}, 3);
        w.addGoal({15, 3}, ANY_ROBOT);
        w.addGoal({9, 11}, ANY_ROBOT);
    }, "Corridor Swap");

    // 2. Croisement en croix (8 robots dédiés)
    writeIfMissing("02_cross_intersection.mapf", [](World& w) {
        w.resize(21, 21);
        for (int y = 0; y < 21; ++y) {
            for (int x = 0; x < 21; ++x) {
                const bool inH = (y >= 9 && y <= 11);
                const bool inV = (x >= 9 && x <= 11);
                if (!inH && !inV) w.grid().setBlocked({x, y}, true);
            }
        }
        w.addRobot({1, 9});  w.addGoal({19, 9}, 0);
        w.addRobot({1, 11}); w.addGoal({19, 11}, 1);
        w.addRobot({19, 10}); w.addGoal({1, 10}, 2);
        w.addRobot({9, 1});  w.addGoal({9, 19}, 3);
        w.addRobot({11, 1}); w.addGoal({11, 19}, 4);
        w.addRobot({10, 19}); w.addGoal({10, 1}, 5);
        w.addRobot({3, 10}); w.addGoal({10, 3}, 6);
        w.addRobot({10, 17}); w.addGoal({17, 10}, 7);
    }, "Cross Intersection");

    // 3. Entrepôt à allées
    writeIfMissing("03_warehouse_aisles.mapf", [](World& w) {
        generateMap(w, GeneratorParams{36, 24, 20, 8, 24, MapStyle::Warehouse, 303});
    }, "Warehouse Aisles");

    // 4. Labyrinthe
    writeIfMissing("04_maze_labyrinth.mapf", [](World& w) {
        generateMap(w, GeneratorParams{35, 25, 24, 4, 16, MapStyle::Maze, 404});
    }, "Maze Labyrinth");

    // 5. Salles & goulots
    writeIfMissing("05_bottleneck_rooms.mapf", [](World& w) {
        generateMap(w, GeneratorParams{32, 22, 16, 6, 18, MapStyle::Rooms, 505});
    }, "Bottleneck Rooms");

    // 6. Stress 150 objectifs
    writeIfMissing("06_stress_150_goals.mapf", [](World& w) {
        generateMap(w, GeneratorParams{30, 20, 15, 2, 150, MapStyle::RandomObstacles, 150});
    }, "Stress 150 Goals");
}

}  // namespace mapf
