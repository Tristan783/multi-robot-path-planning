
#pragma once
#include <memory>
#include <vector>
#include "core/DistanceCache.hpp"
#include "core/World.hpp"
#include "planning/GoalAssigner.hpp"
#include "planning/Planner.hpp"

namespace mapf {

class Simulation {
public:
    explicit Simulation(World& world);

    void replan();

    void invalidatePlans();

    void update(double dtSeconds);

    void step();

    void reset();

    void setRunning(bool r) { running_ = r; }
    bool isRunning() const  { return running_; }
    Time currentTime() const { return time_; }
    void setSecondsPerStep(double s) { secondsPerStep_ = s; }

    const std::vector<Path>& plans() const { return plans_; }

    void setPlanner(std::unique_ptr<Planner> p) { planner_ = std::move(p); }

private:
    World& world_;
    DistanceCache cache_;
    std::unique_ptr<GoalAssigner> assigner_;
    std::unique_ptr<Planner> planner_;
    std::vector<Path> plans_;
    Time time_ = 0;
    bool running_ = false;
    double accumulator_ = 0.0;
    double secondsPerStep_ = 0.3;
};

}  // namespace mapf
