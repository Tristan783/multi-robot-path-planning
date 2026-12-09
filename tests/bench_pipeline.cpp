#include "core/DistanceCache.hpp"
#include "core/Grid.hpp"
#include "core/MapGenerator.hpp"
#include "core/SceneIO.hpp"
#include "core/World.hpp"
#include "planning/GoalAssigner.hpp"
#include "planning/PrioritizedPlanner.hpp"
#include "sim/Simulation.hpp"

#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <filesystem>
#include <iostream>
#include <random>
#include <sstream>
#include <string>
#include <unordered_set>
#include <vector>

using namespace mapf;

namespace {

class CoutSilencer {
public:
    CoutSilencer() : oldBuf_(std::cout.rdbuf(sink_.rdbuf())) {}
    ~CoutSilencer() { std::cout.rdbuf(oldBuf_); }

    CoutSilencer(const CoutSilencer&) = delete;
    CoutSilencer& operator=(const CoutSilencer&) = delete;

private:
    std::ostringstream sink_;
    std::streambuf* oldBuf_;
};

Cell posAt(const Path& p, std::size_t t) {
    return p[std::min(t, p.size() - 1)];
}

void assertValidPlans(const World& world, const std::vector<Path>& plans, const std::string& label) {
    std::size_t maxLen = 0;
    for (const Robot& r : world.robots()) {
        const auto idx = static_cast<std::size_t>(r.id);
        if (idx >= plans.size() || plans[idx].empty()) {
            std::cerr << "[FAIL] " << label << ": missing path for robot " << r.id << "\n";
            assert(false);
        }
        const Path& p = plans[idx];
        if (p[0] != r.pos) {
            std::cerr << "[FAIL] " << label << ": robot " << r.id << " does not start at pos\n";
            assert(false);
        }
        for (std::size_t t = 0; t < p.size(); ++t) {
            if (world.grid().isBlocked(p[t])) {
                std::cerr << "[FAIL] " << label << ": robot " << r.id << " steps on wall at t=" << t << "\n";
                assert(false);
            }
            if (t > 0) {
                const int d = std::abs(p[t].x - p[t - 1].x) + std::abs(p[t].y - p[t - 1].y);
                if (d > 1) {
                    std::cerr << "[FAIL] " << label << ": robot " << r.id << " jumped >1 cell at t=" << t << "\n";
                    assert(false);
                }
            }
        }
        maxLen = std::max(maxLen, p.size());
    }

    const auto& robots = world.robots();
    for (std::size_t t = 0; t < maxLen; ++t) {
        for (std::size_t i = 0; i < robots.size(); ++i) {
            const Path& pA = plans[static_cast<std::size_t>(robots[i].id)];
            const Cell aNow = posAt(pA, t);
            for (std::size_t j = i + 1; j < robots.size(); ++j) {
                const Path& pB = plans[static_cast<std::size_t>(robots[j].id)];
                const Cell bNow = posAt(pB, t);
                if (aNow == bNow) {
                    std::cerr << "[FAIL] " << label << ": vertex collision at t=" << t
                              << " (" << aNow.x << "," << aNow.y << ")\n";
                    assert(false);
                }
                if (t > 0) {
                    const Cell aPrev = posAt(pA, t - 1);
                    const Cell bPrev = posAt(pB, t - 1);
                    if (aNow == bPrev && bNow == aPrev && aNow != aPrev) {
                        std::cerr << "[FAIL] " << label << ": edge swap collision at t=" << t << "\n";
                        assert(false);
                    }
                }
            }
        }
    }
}

std::size_t computeMakespan(const std::vector<Path>& plans) {
    std::size_t mk = 0;
    for (const Path& p : plans) {
        if (p.size() > 1) mk = std::max(mk, p.size() - 1);
    }
    return mk;
}

std::pair<const char*, int> dominantStage(double cacheMs, double assignMs, double planMs, double totalMs) {
    const char* name = "Cache";
    double best = cacheMs;
    if (assignMs > best) {
        name = "Assign";
        best = assignMs;
    }
    if (planMs > best) {
        name = "Plan";
        best = planMs;
    }
    const int pct = (totalMs > 0.0)
        ? std::min(100, static_cast<int>(std::round(100.0 * best / totalMs)))
        : 0;
    return {name, pct};
}

void printHeader(const char* title) {
    std::printf("\n=== %s ===\n", title);
    std::printf("%-30s | %9s | %9s | %9s | %9s | %-13s | %8s\n",
                "Scenario", "Cache(ms)", "Assign(ms)", "Plan(ms)", "Total(ms)", "Bottleneck", "Makespan");
    std::printf("-------------------------------+-----------+-----------+-----------+-----------+---------------+---------\n");
}

void printRow(const std::string& label,
              double cacheMs,
              double assignMs,
              double planMs,
              double totalMs,
              std::size_t makespan) {
    const auto [dom, pct] = dominantStage(cacheMs, assignMs, planMs, totalMs);
    char bbuf[32];
    std::snprintf(bbuf, sizeof(bbuf), "%s (%d%%)", dom, pct);
    std::printf("%-30s | %9.3f | %9.3f | %9.3f | %9.3f | %-13s | %8zu\n",
                label.c_str(), cacheMs, assignMs, planMs, totalMs, bbuf, makespan);
}

void populateRandomWorld(World& world, int wallPct, int numRobots, int numGoals, std::uint32_t seed) {
    std::mt19937 rng(seed);
    const int w = world.grid().width();
    const int h = world.grid().height();

    for (int y = 0; y < h; ++y) {
        for (int x = 0; x < w; ++x) {
            if (static_cast<int>(rng() % 100) < wallPct) {
                world.grid().setBlocked({x, y}, true);
            }
        }
    }

    auto randomFreeCell = [&]() -> Cell {
        while (true) {
            Cell c{static_cast<int>(rng() % w), static_cast<int>(rng() % h)};
            if (!world.grid().isBlocked(c) && !world.robotAt(c).has_value() && !world.goalAt(c).has_value()) {
                return c;
            }
        }
    };

    for (int i = 0; i < numRobots; ++i) {
        const bool ok = world.addRobot(randomFreeCell());
        assert(ok);
        (void)ok;
    }
    for (int i = 0; i < numGoals; ++i) {
        const bool ok = world.addGoal(randomFreeCell(), ANY_ROBOT);
        assert(ok);
        (void)ok;
    }
}

void runSingleAndPrint(const std::string& label, World& world) {
    Simulation sim(world);
    {
        CoutSilencer silence;
        sim.replan();
    }
    assertValidPlans(world, sim.plans(), label);
    const ReplanStats& rs = sim.replanStats();
    printRow(label, rs.cache.lastMs, rs.assign.lastMs, rs.plan.lastMs, rs.total.lastMs,
             computeMakespan(sim.plans()));
}

void benchScalingGoals() {
    printHeader("1. Scaling Goals (30x20, 15% walls)");
    for (int goals : {5, 15, 25, 35}) {
        World world(30, 20);
        populateRandomWorld(world, 15, 4, goals, 100 + static_cast<std::uint32_t>(goals));
        runSingleAndPrint("4R / " + std::to_string(goals) + "G", world);
    }
    {
        World world(30, 20);
        populateRandomWorld(world, 15, 2, 150, 150);
        runSingleAndPrint("2R / 150G (user stress)", world);
    }
}

void benchScalingRobots() {
    printHeader("2. Scaling Robots (30x20, 15% walls, 15 goals)");
    for (int robots : {2, 6, 12, 18}) {
        World world(30, 20);
        populateRandomWorld(world, 15, robots, 15, 200 + static_cast<std::uint32_t>(robots));
        runSingleAndPrint(std::to_string(robots) + "R / 15G", world);
    }
}

void benchScalingGridSize() {
    printHeader("3. Scaling Grid Size (4 robots, 12 goals, 15% walls)");
    struct GridSpec { int w; int h; };
    for (GridSpec gs : {GridSpec{30, 20}, GridSpec{60, 40}, GridSpec{100, 60}}) {
        World world(gs.w, gs.h);
        populateRandomWorld(world, 15, 4, 12, 300 + static_cast<std::uint32_t>(gs.w));
        runSingleAndPrint(std::to_string(gs.w) + "x" + std::to_string(gs.h), world);
    }
}

void verifyItineraries(const World& world,
                       const DistanceCache& cache,
                       const std::vector<Itinerary>& itineraries,
                       const std::string& label) {
    assert(itineraries.size() == world.robots().size());
    std::unordered_set<GoalId> seen;

    for (std::size_t i = 0; i < itineraries.size(); ++i) {
        const Itinerary& it = itineraries[i];
        const Robot* robot = world.findRobot(it.robot);
        assert(robot != nullptr);

        int expectedLen = 0;
        Cell cur = robot->pos;
        for (GoalId gid : it.goals) {
            const Goal* g = world.findGoal(gid);
            assert(g != nullptr && !g->done);
            assert(g->owner == ANY_ROBOT || g->owner == robot->id);
            const bool inserted = seen.insert(gid).second;
            assert(inserted && "duplicate goal in itineraries");
            (void)inserted;

            const int d = cache.distance(gid, cur, world.grid());
            assert(d < DistanceCache::INF);
            expectedLen += d;
            cur = g->pos;
        }
        if (it.estimatedLength != expectedLen) {
            std::cerr << "[FAIL] " << label << ": estimatedLength=" << it.estimatedLength
                      << " != expected=" << expectedLen << "\n";
            assert(false);
        }
    }

    // Check every reachable active goal is assigned
    for (const Goal& g : world.goals()) {
        if (g.done) continue;
        bool reachable = false;
        for (const Robot& r : world.robots()) {
            if ((g.owner == ANY_ROBOT || g.owner == r.id) &&
                cache.distance(g.id, r.pos, world.grid()) < DistanceCache::INF) {
                reachable = true;
                break;
            }
        }
        if (reachable && !seen.contains(g.id)) {
            std::cerr << "[FAIL] " << label << ": reachable goal " << g.id << " unassigned\n";
            assert(false);
        }
    }
}

void testGreedyAssignerCorrectness() {
    World world(20, 15);
    world.addRobot({2, 2});
    world.addRobot({15, 2});
    world.addRobot({8, 12});

    world.addGoal({4, 2}, ANY_ROBOT);
    world.addGoal({14, 3}, ANY_ROBOT);
    world.addGoal({9, 10}, ANY_ROBOT);
    world.addGoal({3, 5}, 0);
    world.addGoal({16, 11}, ANY_ROBOT);

    DistanceCache cache;
    cache.ensureUpToDate(world);
    GreedyAssigner assigner;

    // 1. Cold start
    auto base = assigner.assign(world, cache);
    verifyItineraries(world, cache, base, "cold assign");

    // 2. Mixed mutations + warm-start:
    //    - mark goal done
    //    - delete a goal
    //    - add new goals
    //    - delete a robot
    //    - seal one goal inside walls so it becomes unreachable
    world.goals()[0].done = true;
    world.removeAt({14, 3});
    world.addGoal({6, 6}, ANY_ROBOT);
    world.addGoal({12, 8}, ANY_ROBOT);
    world.removeAt({15, 2}); // remove robot 1
    // Seal {16, 11}
    for (int dx = -1; dx <= 1; ++dx) {
        for (int dy = -1; dy <= 1; ++dy) {
            if (dx != 0 || dy != 0) {
                world.grid().setBlocked({16 + dx, 11 + dy}, true);
            }
        }
    }
    cache.ensureUpToDate(world);

    AssignOptions warmOpts;
    warmOpts.warmStart = &base;
    auto warmed = assigner.assign(world, cache, warmOpts);
    verifyItineraries(world, cache, warmed, "warm assign after mixed mutations");

    // 3. Anytime budget mode on 4R / 35G
    World large(30, 20);
    populateRandomWorld(large, 15, 4, 35, 777);
    cache.ensureUpToDate(large);

    AssignOptions budgetOpts;
    budgetOpts.timeBudgetMs = 1.0;
    auto anytime = assigner.assign(large, cache, budgetOpts);
    verifyItineraries(large, cache, anytime, "anytime 1ms budget (4R/35G)");

    std::cout << "[PASS] GreedyAssigner correctness (cold, warm mutations, anytime budget)\n";
}

void testSelectiveDistanceCache() {
    World world(20, 15);
    world.addGoal({2, 2}, ANY_ROBOT);
    world.addGoal({17, 2}, ANY_ROBOT);
    world.addGoal({17, 12}, ANY_ROBOT);
    const GoalId g0 = world.goals()[0].id;
    const GoalId g1 = world.goals()[1].id;
    const GoalId g2 = world.goals()[2].id;

    DistanceCache cache;
    cache.ensureUpToDate(world);
    assert(cache.staleGoalCount(world) == 0);

    // Wall 1: all 3 goals stale
    world.grid().setBlocked({5, 5}, true);
    assert(cache.staleGoalCount(world) == 3);
    cache.ensureGoalUpToDate(g0, world);
    assert(cache.staleGoalCount(world) == 2);

    // Wall 2: g0 stale by 1, g1 & g2 stale by 2 -> update g1 only
    world.grid().setBlocked({6, 6}, true);
    cache.ensureGoalUpToDate(g1, world);
    assert(cache.staleGoalCount(world) == 2);

    // Finish g2 and g0 -> verify all match a fresh full cache
    cache.ensureGoalsUpToDate({g2, g0}, world);
    assert(cache.staleGoalCount(world) == 0);

    DistanceCache ref;
    ref.ensureUpToDate(world);
    for (GoalId gid : {g0, g1, g2}) {
        assert(cache.field(gid) != nullptr && ref.field(gid) != nullptr);
        assert(*cache.field(gid) == *ref.field(gid));
        (void)gid;
    }

    // Time-sliced budget update
    world.grid().setBlocked({7, 7}, true);
    assert(cache.staleGoalCount(world) == 3);
    const std::size_t rem = cache.updateWithinBudget(world, {g2}, 0.0001);
    assert(rem <= 2);
    (void)rem;
    const std::size_t remAfter = cache.updateWithinBudget(world, {}, 100.0);
    assert(remAfter == 0);
    (void)remAfter;

    // Prune done goal
    world.goals()[0].done = true;
    cache.ensureGoalUpToDate(g1, world);
    assert(cache.field(g0) == nullptr);

    // Shortcut gain O(4) check
    World shortcutWorld(20, 15);
    for (int y = 1; y < 15; ++y) shortcutWorld.grid().setBlocked({10, y}, true);
    shortcutWorld.addGoal({14, 10}, ANY_ROBOT);
    DistanceCache scCache;
    scCache.ensureUpToDate(shortcutWorld);
    shortcutWorld.grid().setBlocked({10, 10}, false);
    assert(scCache.estimateShortcutGain({10, 10}, shortcutWorld.grid()) > 0);
    shortcutWorld.grid().setBlocked({0, 0}, true);
    scCache.ensureUpToDate(shortcutWorld);
    shortcutWorld.grid().setBlocked({0, 0}, false);
    assert(scCache.estimateShortcutGain({0, 0}, shortcutWorld.grid()) == 0);

    std::cout << "[PASS] Selective DistanceCache (per-goal, min-cursor trim, budget, shortcut)\n";
}

void testReplanSubset() {
    World world(15, 10);
    world.addRobot({1, 5}); // id 0
    world.addRobot({1, 2}); // id 1
    world.addGoal({13, 5}, 0);
    world.addGoal({13, 2}, 1);

    Simulation sim(world);
    {
        CoutSilencer silence;
        sim.replan(false);
    }
    sim.step();
    sim.step();
    assert(sim.currentTime() == 2);

    // Block only robot 0 ahead
    world.grid().setBlocked({6, 5}, true);
    DistanceCache cache;
    cache.ensureUpToDate(world);

    PrioritizedPlanner planner;
    auto repaired = planner.replanSubset(world, sim.itineraries(), cache,
                                         sim.plans(), {0}, sim.currentTime());
    assert(repaired.has_value());
    assertValidPlans(world, *repaired, "replanSubset detour");

    // Non-dirty robot 1 should keep its exact suffix
    const Path& oldR1 = sim.plans()[1];
    const Path expectedR1(oldR1.begin() + 2, oldR1.end());
    assert((*repaired)[1] == expectedR1);
    (void)expectedR1;

    // Box robot 0 completely -> must return nullopt (escalate)
    const Cell p0 = world.robots()[0].pos;
    world.grid().setBlocked({p0.x + 1, p0.y}, true);
    world.grid().setBlocked({p0.x - 1, p0.y}, true);
    world.grid().setBlocked({p0.x, p0.y + 1}, true);
    world.grid().setBlocked({p0.x, p0.y - 1}, true);
    cache.ensureUpToDate(world);
    auto failed = planner.replanSubset(world, sim.itineraries(), cache,
                                       *repaired, {0}, 0);
    assert(!failed.has_value());
    (void)failed;

    std::cout << "[PASS] PrioritizedPlanner::replanSubset (local repair & escalation)\n";
}

void testPlanOrchestrator() {
    World world(20, 15);
    world.addRobot({2, 2});
    world.addRobot({2, 12});
    world.addGoal({17, 2}, 0);
    world.addGoal({17, 12}, 1);

    Simulation sim(world);
    auto& cfg = sim.orchestratorConfig();
    cfg.debounceSec = 0.10;
    cfg.minCooldownSec = 0.0;
    cfg.maxDriftRatio = 0.20;

    {
        CoutSilencer silence;
        sim.replan(false);
    }

    // 1. Wall off-path -> Level 0 (no replan)
    world.grid().setBlocked({10, 7}, true);
    sim.onWallChanged({10, 7}, true);
    sim.update(0.016);
    assert(sim.orchestratorStatus().level1Count == 0);
    assert(sim.orchestratorStatus().level2Count == 0);
    assert(sim.orchestratorStatus().level3Count == 0);

    // 2. Wall on robot 0's path -> Level 1 LocalRepair
    world.grid().setBlocked({8, 2}, true);
    sim.onWallChanged({8, 2}, true);
    sim.update(0.016);
    assert(sim.orchestratorStatus().level1Count == 1);
    assert(sim.orchestratorStatus().level3Count == 0);
    assertValidPlans(world, sim.plans(), "orchestrator level1");

    // 3. Remove wall creating shortcut -> deferred during drag, Level 3 after debounce
    for (int y = 0; y <= 5; ++y) world.grid().setBlocked({10, y}, true);
    sim.forceFullReplan();
    const std::size_t l3Before = sim.orchestratorStatus().level3Count;
    (void)l3Before;

    sim.setUserEditing(true);
    world.grid().setBlocked({10, 2}, false);
    sim.onWallChanged({10, 2}, false);
    sim.update(0.20); // still dragging -> must not run Level 3
    assert(sim.orchestratorStatus().level3Count == l3Before);

    sim.setUserEditing(false);
    sim.update(0.05); // before debounce
    assert(sim.orchestratorStatus().level3Count == l3Before);
    sim.update(0.06); // past 0.10s debounce -> Level 3 triggers
    assert(sim.orchestratorStatus().level3Count == l3Before + 1);
    assertValidPlans(world, sim.plans(), "orchestrator shortcut level3");

    // 4. Detour drift exceeding maxDriftRatio -> triggers Level 3
    cfg.maxDriftRatio = 0.10;
    cfg.debounceSec = 0.02;
    const std::size_t l3PreDrift = sim.orchestratorStatus().level3Count;
    (void)l3PreDrift;
    for (int y = 1; y <= 5; ++y) {
        if (world.grid().setBlocked({11, y}, true)) {
            sim.onWallChanged({11, y}, true);
        }
    }
    sim.update(0.03);
    if (sim.orchestratorStatus().level3Count == l3PreDrift) {
        sim.update(0.03);
    }
    assert(sim.orchestratorStatus().level3Count >= l3PreDrift + 1);
    assert(sim.orchestratorStatus().driftRatio == 0.0);
    assertValidPlans(world, sim.plans(), "orchestrator drift level3");

    std::cout << "[PASS] PlanOrchestrator (Level 0/1/3, drag debounce, shortcut, drift)\n";
}

void testSceneIOAndGenerator() {
    // 1. Test all 4 MapGenerator styles
    for (MapStyle style : {MapStyle::RandomObstacles, MapStyle::Warehouse,
                           MapStyle::Maze, MapStyle::Rooms}) {
        World w(10, 10);
        GeneratorParams p;
        p.width = 24;
        p.height = 18;
        p.wallPercent = 20;
        p.robotCount = 4;
        p.goalCount = 10;
        p.style = style;
        p.seed = 77;
        generateMap(w, p);
        assert(w.grid().width() == 24 && w.grid().height() == 18);
        assert(w.robots().size() == 4);
        assert(w.goals().size() == 10);
    }

    // 2. Round-trip saveScene / loadScene
    World orig(16, 12);
    orig.grid().setBlocked({4, 5}, true);
    orig.grid().setBlocked({4, 6}, true);
    orig.addRobotWithId(2, {1, 1});
    orig.addRobotWithId(5, {10, 8});
    orig.addGoal({12, 3}, ANY_ROBOT);
    orig.addGoal({7, 9}, 5);

    const std::filesystem::path tmpFile =
        std::filesystem::temp_directory_path() / "mapf_roundtrip_test.mapf";
    const bool saved = saveScene(orig, tmpFile.string(), "Roundtrip Test");
    assert(saved);
    (void)saved;

    World loaded(4, 4);
    std::string loadedName;
    const bool okLoad = loadScene(loaded, tmpFile.string(), &loadedName);
    assert(okLoad);
    (void)okLoad;
    assert(loadedName == "Roundtrip Test");
    assert(loaded.grid().width() == 16 && loaded.grid().height() == 12);
    assert(loaded.grid().isBlocked({4, 5}) && loaded.grid().isBlocked({4, 6}));
    assert(!loaded.grid().isBlocked({0, 0}));
    assert(loaded.robots().size() == 2);
    assert(loaded.findRobot(2) != nullptr && loaded.findRobot(2)->pos == (Cell{1, 1}));
    assert(loaded.findRobot(5) != nullptr && loaded.findRobot(5)->pos == (Cell{10, 8}));
    assert(loaded.goals().size() == 2);
    assert(loaded.goals()[0].pos == (Cell{12, 3}) && loaded.goals()[0].owner == ANY_ROBOT);
    assert(loaded.goals()[1].pos == (Cell{7, 9}) && loaded.goals()[1].owner == 5);
    std::filesystem::remove(tmpFile);

    // 3. Default presets creation, listing, loading, and planning validity
    const std::string dir = resolvePresetsDir();
    ensureDefaultPresets(dir);
    const std::vector<PresetInfo> presets = listPresets(dir);
    assert(presets.size() >= 6);
    for (const PresetInfo& info : presets) {
        World pw(4, 4);
        assert(loadScene(pw, info.path));
        Simulation sim(pw);
        {
            CoutSilencer silence;
            sim.replan(false);
        }
        assertValidPlans(pw, sim.plans(), "preset " + info.name);
    }

    std::cout << "[PASS] SceneIO, MapGenerator & all default presets (" << presets.size() << ")\n";
}

void benchInteractiveWarmReplans() {
    printHeader("4. Interactive Edits (30x20, 6 robots, 20 goals: cold vs 20x 1-wall edits)");
    constexpr int iters = 20;

    auto runSequence = [&](bool useWarmStart, const std::string& rowLabel, bool printCold) {
        World world(30, 20);
        populateRandomWorld(world, 15, 6, 20, 404);
        Simulation sim(world);

        {
            CoutSilencer silence;
            sim.replan(false);
        }
        assertValidPlans(world, sim.plans(), rowLabel + " cold");
        if (printCold) {
            const ReplanStats& cold = sim.replanStats();
            printRow("Cold initial replan", cold.cache.lastMs, cold.assign.lastMs,
                     cold.plan.lastMs, cold.total.lastMs, computeMakespan(sim.plans()));
        }

        std::mt19937 rng(505);
        const int w = world.grid().width();
        const int h = world.grid().height();
        double sumCache = 0.0;
        double sumAssign = 0.0;
        double sumPlan = 0.0;
        double sumTotal = 0.0;
        std::size_t sumMakespan = 0;

        for (int it = 0; it < iters; ++it) {
            while (true) {
                Cell c{static_cast<int>(rng() % w), static_cast<int>(rng() % h)};
                if (!world.robotAt(c).has_value() && !world.goalAt(c).has_value()) {
                    world.grid().setBlocked(c, !world.grid().isBlocked(c));
                    break;
                }
            }
            {
                CoutSilencer silence;
                sim.replan(useWarmStart);
            }
            assertValidPlans(world, sim.plans(), rowLabel + " #" + std::to_string(it));
            const ReplanStats& rs = sim.replanStats();
            sumCache  += rs.cache.lastMs;
            sumAssign += rs.assign.lastMs;
            sumPlan   += rs.plan.lastMs;
            sumTotal  += rs.total.lastMs;
            sumMakespan += computeMakespan(sim.plans());
        }

        printRow(rowLabel, sumCache / iters, sumAssign / iters,
                 sumPlan / iters, sumTotal / iters, sumMakespan / iters);
    };

    runSequence(true,  "Warm avg (Option A+B)", true);
    runSequence(false, "Cold avg (Option A only)", false);
}

void benchCorridorAndUnreachable() {
    printHeader("5. Stress Corridor & Unreachable Goal (30x20)");

    // 5a: Narrow 1-cell bottleneck at x = 15, gate at y = 10, 4 robots crossing
    {
        World world(30, 20);
        for (int y = 0; y < 20; ++y) {
            if (y != 10) world.grid().setBlocked({15, y}, true);
        }
        world.addRobot({12, 9});
        world.addRobot({12, 11});
        world.addRobot({18, 9});
        world.addRobot({18, 11});

        world.addGoal({20, 9}, 0);
        world.addGoal({20, 11}, 1);
        world.addGoal({10, 9}, 2);
        world.addGoal({10, 11}, 3);
        world.addGoal({22, 10}, ANY_ROBOT);
        world.addGoal({8, 10}, ANY_ROBOT);

        runSingleAndPrint("Corridor bottleneck (4R/6G)", world);
    }

    // 5b: Sealed room with unreachable goal + 3 reachable goals
    {
        World world(30, 20);
        for (int x = 22; x < 28; ++x) {
            world.grid().setBlocked({x, 2}, true);
            world.grid().setBlocked({x, 7}, true);
        }
        for (int y = 2; y <= 7; ++y) {
            world.grid().setBlocked({22, y}, true);
            world.grid().setBlocked({27, y}, true);
        }
        world.addRobot({3, 5});
        world.addRobot({5, 12});
        world.addGoal({24, 4}, ANY_ROBOT); // unreachable inside sealed room
        world.addGoal({10, 5}, ANY_ROBOT);
        world.addGoal({14, 12}, ANY_ROBOT);
        world.addGoal({18, 8}, ANY_ROBOT);

        runSingleAndPrint("Unreachable goal (2R/4G)", world);
    }
}

}  // namespace

int main() {
#ifdef NDEBUG
    std::cout << "MAPF Pipeline Benchmark [Release / NDEBUG]\n";
#else
    std::cout << "MAPF Pipeline Benchmark [Debug]\n";
#endif

    testGreedyAssignerCorrectness();
    testSelectiveDistanceCache();
    testReplanSubset();
    testPlanOrchestrator();
    testSceneIOAndGenerator();
    benchScalingGoals();
    benchScalingRobots();
    benchScalingGridSize();
    benchInteractiveWarmReplans();
    benchCorridorAndUnreachable();

    std::cout << "\nAll pipeline benchmarks & plan validity checks PASSED.\n";
    return 0;
}
