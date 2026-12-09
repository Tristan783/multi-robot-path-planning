#include "sim/PlanOrchestrator.hpp"
#include <algorithm>
#include <chrono>
#include <limits>

namespace mapf {

namespace {

int pathLength(const Path& p) {
    return p.size() > 1 ? static_cast<int>(p.size() - 1) : 0;
}

std::vector<GoalId> goalsForRobots(const std::vector<Itinerary>& itineraries,
                                   const std::unordered_set<RobotId>& robots) {
    std::vector<GoalId> out;
    for (const Itinerary& it : itineraries) {
        if (!robots.contains(it.robot)) continue;
        out.insert(out.end(), it.goals.begin(), it.goals.end());
    }
    return out;
}

std::vector<GoalId> allItineraryGoals(const std::vector<Itinerary>& itineraries) {
    std::vector<GoalId> out;
    for (const Itinerary& it : itineraries) {
        out.insert(out.end(), it.goals.begin(), it.goals.end());
    }
    return out;
}

}  // namespace

void PlanOrchestrator::onWallChanged(Cell c,
                                     bool blocked,
                                     const World& world,
                                     const DistanceCache& cache,
                                     Time currentTime,
                                     bool isRunning) {
    timeSinceLastEdit_ = 0.0;
    const Grid& grid = world.grid();
    if (!grid.inBounds(c)) return;

    if (blocked) {
        const std::size_t idx = static_cast<std::size_t>(grid.indexOf(c));
        if (idx < cellUsers_.size()) {
            for (const CellVisit& visit : cellUsers_[idx]) {
                if (visit.lastT >= currentTime) {
                    dirtyRobots_.insert(visit.robot);
                    if (isRunning && visit.firstT <= currentTime + config_.imminentHorizon) {
                        imminentCollision_ = true;
                    }
                }
            }
        }
    } else {
        if (cache.estimateShortcutGain(c, grid) > 0) {
            hasPotentialShortcut_ = true;
        }
    }
}

void PlanOrchestrator::onRobotChanged() {
    topologyChanged_ = true;
    timeSinceLastEdit_ = 0.0;
}

void PlanOrchestrator::onGoalChanged() {
    topologyChanged_ = true;
    timeSinceLastEdit_ = 0.0;
}

void PlanOrchestrator::setUserEditing(bool editing) {
    userEditing_ = editing;
    if (!editing) {
        timeSinceLastEdit_ = 0.0;
    }
}

void PlanOrchestrator::clearPending() {
    dirtyRobots_.clear();
    imminentCollision_ = false;
    topologyChanged_ = false;
    hasPotentialShortcut_ = false;
    status_.pendingFull = false;
}

void PlanOrchestrator::reset() {
    clearPending();
    cellUsers_.clear();
    userEditing_ = false;
    timeSinceLastEdit_ = 0.0;
    cooldownRemaining_ = 0.0;
    refMakespan_ = 0;
    refTotalLen_ = 0;
    elapsedStepsSinceFull_ = 0;
    cumulativeDetourSteps_ = 0;
    status_ = OrchestratorStatus{};
}

void PlanOrchestrator::rebuildCellUsers(const World& world,
                                        const std::vector<Path>& plans) {
    const Grid& grid = world.grid();
    cellUsers_.assign(static_cast<std::size_t>(grid.cellCount()), {});

    for (const Robot& r : world.robots()) {
        const auto rIdx = static_cast<std::size_t>(r.id);
        if (rIdx >= plans.size() || plans[rIdx].empty()) continue;
        const Path& p = plans[rIdx];
        const std::size_t n = p.size();

        for (std::size_t t = 0; t < n; ++t) {
            if (!grid.inBounds(p[t])) continue;
            auto& entries = cellUsers_[static_cast<std::size_t>(grid.indexOf(p[t]))];
            const Time stepT = static_cast<Time>(t);
            const Time endT = (t + 1 == n) ? std::numeric_limits<Time>::max() : stepT;

            auto it = std::find_if(entries.begin(), entries.end(), [&](const CellVisit& v) {
                return v.robot == r.id;
            });
            if (it == entries.end()) {
                entries.push_back({r.id, stepT, endT});
            } else {
                it->lastT = std::max(it->lastT, endT);
            }
        }
    }
}

void PlanOrchestrator::updateDriftAfterRepair(const std::vector<Path>& oldPlans,
                                              const std::vector<Path>& newPlans,
                                              Time currentTimeBeforeUpdate) {
    elapsedStepsSinceFull_ += std::max(0, currentTimeBeforeUpdate);

    int newMakespan = 0;
    for (std::size_t r = 0; r < newPlans.size(); ++r) {
        const int newLen = pathLength(newPlans[r]);
        newMakespan = std::max(newMakespan, newLen);

        int oldRem = 0;
        if (r < oldPlans.size() && !oldPlans[r].empty()) {
            const int oldLen = pathLength(oldPlans[r]);
            oldRem = std::max(0, oldLen - std::max(0, currentTimeBeforeUpdate));
        }
        if (newLen > oldRem) {
            cumulativeDetourSteps_ += (newLen - oldRem);
        }
    }

    double makespanDrift = 0.0;
    if (refMakespan_ > 0) {
        const int effectiveMakespan = elapsedStepsSinceFull_ + newMakespan;
        makespanDrift = std::max(0.0,
            static_cast<double>(effectiveMakespan - refMakespan_) / refMakespan_);
    } else if (newMakespan > 0) {
        makespanDrift = 1.0;
    }

    double totalDrift = 0.0;
    if (refTotalLen_ > 0) {
        totalDrift = static_cast<double>(cumulativeDetourSteps_) / refTotalLen_;
    }

    status_.driftRatio = std::max(makespanDrift, totalDrift);
    if (status_.driftRatio >= config_.maxDriftRatio) {
        status_.pendingFull = true;
    }
}

void PlanOrchestrator::onPlansUpdated(const World& world,
                                      const std::vector<Path>& plans,
                                      Time currentTimeBeforeUpdate,
                                      bool isFullReoptimize) {
    rebuildCellUsers(world, plans);
    if (isFullReoptimize) {
        refMakespan_ = 0;
        refTotalLen_ = 0;
        for (const Path& p : plans) {
            const int len = pathLength(p);
            refMakespan_ = std::max(refMakespan_, len);
            refTotalLen_ += len;
        }
        elapsedStepsSinceFull_ = 0;
        cumulativeDetourSteps_ = 0;
        status_.driftRatio = 0.0;
        status_.pendingFull = false;
    }
    (void)currentTimeBeforeUpdate;
}

void PlanOrchestrator::updateCooldown(double updateMs) {
    const double cd = (updateMs / 1000.0) / std::max(0.05, config_.cpuFraction);
    cooldownRemaining_ = std::clamp(cd, config_.minCooldownSec, config_.maxCooldownSec);
}

ReplanLevel PlanOrchestrator::runLocalOrPaths(World& world,
                                              DistanceCache& cache,
                                              Planner& planner,
                                              const std::vector<Itinerary>& itineraries,
                                              std::vector<Path>& plans,
                                              Time& simTime,
                                              double& accumulator,
                                              ReplanStats& stats) {
    const auto t0 = std::chrono::steady_clock::now();
    const std::size_t maxLocalRobots = std::max<std::size_t>(2, world.robots().size() / 2);

    if (dirtyRobots_.size() <= maxLocalRobots && !itineraries.empty() && !plans.empty()) {
        std::vector<RobotId> dirtyList(dirtyRobots_.begin(), dirtyRobots_.end());
        const std::vector<GoalId> dirtyGoals = goalsForRobots(itineraries, dirtyRobots_);
        {
            ScopedTimer t(stats.cache);
            cache.ensureGoalsUpToDate(dirtyGoals, world);
        }

        std::optional<std::vector<Path>> repaired;
        {
            ScopedTimer t(stats.plan);
            repaired = planner.replanSubset(world, itineraries, cache, plans, dirtyList, simTime);
        }

        if (repaired.has_value()) {
            const Time oldTime = simTime;
            updateDriftAfterRepair(plans, *repaired, oldTime);
            plans = std::move(*repaired);
            simTime = 0;
            accumulator = 0.0;
            dirtyRobots_.clear();
            imminentCollision_ = false;
            onPlansUpdated(world, plans, oldTime, false);

            const double ms = std::chrono::duration<double, std::milli>(
                std::chrono::steady_clock::now() - t0).count();
            stats.total.record(ms);
            updateCooldown(ms);
            ++status_.level1Count;
            status_.lastLevel = ReplanLevel::LocalRepair;
            return ReplanLevel::LocalRepair;
        }
    }

    // Escalade Niveau 2 : replanifier tous les chemins avec les mêmes itinéraires.
    const std::vector<GoalId> goals = allItineraryGoals(itineraries);
    {
        ScopedTimer t(stats.cache);
        cache.ensureGoalsUpToDate(goals, world);
    }
    std::vector<Path> newPlans;
    {
        ScopedTimer t(stats.plan);
        newPlans = planner.plan(world, itineraries, cache);
    }

    const Time oldTime = simTime;
    updateDriftAfterRepair(plans, newPlans, oldTime);
    plans = std::move(newPlans);
    simTime = 0;
    accumulator = 0.0;
    dirtyRobots_.clear();
    imminentCollision_ = false;
    onPlansUpdated(world, plans, oldTime, false);

    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    stats.total.record(ms);
    updateCooldown(ms);
    ++status_.level2Count;
    status_.lastLevel = ReplanLevel::ReplanPaths;
    return ReplanLevel::ReplanPaths;
}

ReplanLevel PlanOrchestrator::runFullReoptimize(World& world,
                                                DistanceCache& cache,
                                                GoalAssigner& assigner,
                                                Planner& planner,
                                                std::vector<Itinerary>& itineraries,
                                                std::vector<Path>& plans,
                                                Time& simTime,
                                                double& accumulator,
                                                ReplanStats& stats) {
    const auto t0 = std::chrono::steady_clock::now();
    {
        ScopedTimer t(stats.cache);
        cache.ensureUpToDate(world);
    }
    {
        ScopedTimer t(stats.assign);
        AssignOptions opts;
        opts.warmStart = !itineraries.empty() ? &itineraries : nullptr;
        opts.timeBudgetMs = config_.assignAnytimeMs;
        itineraries = assigner.assign(world, cache, opts);
    }
    {
        ScopedTimer t(stats.plan);
        plans = planner.plan(world, itineraries, cache);
    }

    const Time oldTime = simTime;
    simTime = 0;
    accumulator = 0.0;
    clearPending();
    onPlansUpdated(world, plans, oldTime, true);

    const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - t0).count();
    stats.total.record(ms);
    updateCooldown(ms);
    ++status_.level3Count;
    status_.lastLevel = ReplanLevel::FullReoptimize;
    return ReplanLevel::FullReoptimize;
}

ReplanLevel PlanOrchestrator::tick(double dtSec,
                                   World& world,
                                   DistanceCache& cache,
                                   GoalAssigner& assigner,
                                   Planner& planner,
                                   std::vector<Itinerary>& itineraries,
                                   std::vector<Path>& plans,
                                   Time& simTime,
                                   double& accumulator,
                                   bool isRunning,
                                   ReplanStats& stats) {
    timeSinceLastEdit_ += dtSec;
    cooldownRemaining_ = std::max(0.0, cooldownRemaining_ - dtSec);

    ReplanLevel executed = ReplanLevel::None;

    const bool wantFull = topologyChanged_ ||
                          (status_.driftRatio >= config_.maxDriftRatio) ||
                          hasPotentialShortcut_ ||
                          status_.pendingFull;
    const bool canRunFull = !userEditing_ &&
                            (timeSinceLastEdit_ >= config_.debounceSec) &&
                            (cooldownRemaining_ <= 0.0);

    if (isRunning && imminentCollision_ && !plans.empty()) {
        if (!itineraries.empty()) {
            executed = runLocalOrPaths(world, cache, planner, itineraries,
                                       plans, simTime, accumulator, stats);
        } else {
            executed = runFullReoptimize(world, cache, assigner, planner,
                                         itineraries, plans, simTime, accumulator, stats);
        }
    } else if (wantFull && canRunFull) {
        executed = runFullReoptimize(world, cache, assigner, planner,
                                     itineraries, plans, simTime, accumulator, stats);
    } else if (!dirtyRobots_.empty() && !topologyChanged_ && cooldownRemaining_ <= 0.0) {
        if (!plans.empty() && !itineraries.empty()) {
            executed = runLocalOrPaths(world, cache, planner, itineraries,
                                       plans, simTime, accumulator, stats);
        }
    } else if (cache.staleGoalCount(world) > 0) {
        const std::vector<GoalId> priority = allItineraryGoals(itineraries);
        cache.updateWithinBudget(world, priority, config_.cacheSliceBudgetMs);
    }

    status_.staleGoals = cache.staleGoalCount(world);
    status_.cooldownMs = cooldownRemaining_ * 1000.0;
    return executed;
}

}  // namespace mapf
