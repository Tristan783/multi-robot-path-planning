#pragma once
#include <algorithm>
#include <memory>
#include <vector>
#include "core/DistanceCache.hpp"
#include "core/World.hpp"
#include "planning/GoalAssigner.hpp"
#include "planning/Planner.hpp"
#include "sim/PlanOrchestrator.hpp"
#include "sim/Profiler.hpp"

namespace mapf {

class Simulation {
public:
    explicit Simulation(World& world);

    void replan(bool useWarmStart = true, double assignBudgetMs = 0.0);
    void forceFullReplan();

    void onWallChanged(Cell c, bool blocked);
    void onRobotChanged();
    void onGoalChanged();
    void setUserEditing(bool editing);

    void invalidatePlans();
    void clearItineraries() { itineraries_.clear(); }
    void onWorldReplaced();

    void update(double dtSeconds);

    void step();

    void reset();

    void setRunning(bool r) { running_ = r; }
    bool isRunning() const  { return running_; }
    Time currentTime() const { return time_; }
    void setSecondsPerStep(double s) { secondsPerStep_ = s; }
    double secondsPerStep() const { return secondsPerStep_; }
    float stepProgress() const {
        if (!running_ || secondsPerStep_ <= 0.0) return 0.0f;
        return static_cast<float>(std::clamp(accumulator_ / secondsPerStep_, 0.0, 1.0));
    }

    const std::vector<Path>& plans() const { return plans_; }
    const std::vector<Itinerary>& itineraries() const { return itineraries_; }
    const ReplanStats& replanStats() const { return replanStats_; }
    const OrchestratorStatus& orchestratorStatus() const { return orchestrator_.status(); }
    OrchestratorConfig& orchestratorConfig() { return orchestrator_.config(); }
    void resetStats() { replanStats_.reset(); }

    void setPlanner(std::unique_ptr<Planner> p) { planner_ = std::move(p); }

private:
    World& world_;
    DistanceCache cache_;
    std::unique_ptr<GoalAssigner> assigner_;
    std::unique_ptr<Planner> planner_;
    std::vector<Itinerary> itineraries_;
    std::vector<Path> plans_;
    ReplanStats replanStats_;
    PlanOrchestrator orchestrator_;
    Time time_ = 0;
    bool running_ = false;
    double accumulator_ = 0.0;
    double secondsPerStep_ = 0.3;
};

}  // namespace mapf
