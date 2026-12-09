#pragma once
#include <cstddef>
#include <unordered_set>
#include <vector>
#include "core/DistanceCache.hpp"
#include "core/Types.hpp"
#include "core/World.hpp"
#include "planning/GoalAssigner.hpp"
#include "planning/Planner.hpp"
#include "sim/Profiler.hpp"

namespace mapf {

enum class ReplanLevel {
    None = 0,
    LocalRepair = 1,
    ReplanPaths = 2,
    FullReoptimize = 3
};

struct OrchestratorConfig {
    double debounceSec        = 0.15;
    double maxDriftRatio      = 0.20;
    double cpuFraction        = 0.25;
    double minCooldownSec     = 0.016;
    double maxCooldownSec     = 1.0;
    double cacheSliceBudgetMs = 3.0;
    double assignAnytimeMs    = 8.0;
    int    imminentHorizon    = 2;
};

struct OrchestratorStatus {
    ReplanLevel lastLevel   = ReplanLevel::None;
    double driftRatio       = 0.0;
    double cooldownMs       = 0.0;
    std::size_t staleGoals  = 0;
    bool pendingFull        = false;
    std::size_t level1Count = 0;
    std::size_t level2Count = 0;
    std::size_t level3Count = 0;
};

class PlanOrchestrator {
public:
    void onWallChanged(Cell c,
                       bool blocked,
                       const World& world,
                       const DistanceCache& cache,
                       Time currentTime,
                       bool isRunning);
    void onRobotChanged();
    void onGoalChanged();
    void setUserEditing(bool editing);

    void onPlansUpdated(const World& world,
                        const std::vector<Path>& plans,
                        Time currentTimeBeforeUpdate,
                        bool isFullReoptimize);
    void clearPending();
    void reset();

    ReplanLevel tick(double dtSec,
                     World& world,
                     DistanceCache& cache,
                     GoalAssigner& assigner,
                     Planner& planner,
                     std::vector<Itinerary>& itineraries,
                     std::vector<Path>& plans,
                     Time& simTime,
                     double& accumulator,
                     bool isRunning,
                     ReplanStats& stats);

    OrchestratorConfig& config() { return config_; }
    const OrchestratorConfig& config() const { return config_; }
    const OrchestratorStatus& status() const { return status_; }

private:
    struct CellVisit {
        RobotId robot;
        Time firstT;
        Time lastT;
    };

    void rebuildCellUsers(const World& world, const std::vector<Path>& plans);
    void updateDriftAfterRepair(const std::vector<Path>& oldPlans,
                                const std::vector<Path>& newPlans,
                                Time currentTimeBeforeUpdate);
    void updateCooldown(double updateMs);

    ReplanLevel runLocalOrPaths(World& world,
                                DistanceCache& cache,
                                Planner& planner,
                                const std::vector<Itinerary>& itineraries,
                                std::vector<Path>& plans,
                                Time& simTime,
                                double& accumulator,
                                ReplanStats& stats);

    ReplanLevel runFullReoptimize(World& world,
                                  DistanceCache& cache,
                                  GoalAssigner& assigner,
                                  Planner& planner,
                                  std::vector<Itinerary>& itineraries,
                                  std::vector<Path>& plans,
                                  Time& simTime,
                                  double& accumulator,
                                  ReplanStats& stats);

    OrchestratorConfig config_;
    OrchestratorStatus status_;

    std::vector<std::vector<CellVisit>> cellUsers_;
    std::unordered_set<RobotId> dirtyRobots_;
    bool imminentCollision_   = false;
    bool topologyChanged_     = false;
    bool hasPotentialShortcut_ = false;
    bool userEditing_         = false;
    double timeSinceLastEdit_ = 0.0;
    double cooldownRemaining_ = 0.0;

    int refMakespan_          = 0;
    int refTotalLen_          = 0;
    int elapsedStepsSinceFull_ = 0;
    int cumulativeDetourSteps_ = 0;
};

}  // namespace mapf
