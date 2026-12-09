#include "sim/Simulation.hpp"
#include "planning/PrioritizedPlanner.hpp"

#include <algorithm>
#include <cstddef>

namespace mapf {

Simulation::Simulation(World& world)
    : world_(world),
      assigner_(std::make_unique<GreedyAssigner>()),
      planner_(std::make_unique<PrioritizedPlanner>()) {}

void Simulation::replan(bool useWarmStart, double assignBudgetMs) {
    ScopedTimer totalTimer(replanStats_.total);
    {
        ScopedTimer t(replanStats_.cache);
        cache_.ensureUpToDate(world_);
    }
    {
        ScopedTimer t(replanStats_.assign);
        AssignOptions opts;
        opts.warmStart = (useWarmStart && !itineraries_.empty()) ? &itineraries_ : nullptr;
        opts.timeBudgetMs = assignBudgetMs;
        itineraries_ = assigner_->assign(world_, cache_, opts);
    }
    {
        ScopedTimer t(replanStats_.plan);
        plans_ = planner_->plan(world_, itineraries_, cache_);
    }
    time_ = 0;
    accumulator_ = 0.0;
    orchestrator_.clearPending();
    orchestrator_.onPlansUpdated(world_, plans_, 0, true);
}

void Simulation::forceFullReplan() {
    replan(false, 0.0);
}

void Simulation::onWallChanged(Cell c, bool blocked) {
    orchestrator_.onWallChanged(c, blocked, world_, cache_, time_, running_);
}

void Simulation::onRobotChanged() {
    orchestrator_.onRobotChanged();
}

void Simulation::onGoalChanged() {
    orchestrator_.onGoalChanged();
}

void Simulation::setUserEditing(bool editing) {
    orchestrator_.setUserEditing(editing);
}

void Simulation::invalidatePlans() {
    plans_.clear();
    time_ = 0;
    accumulator_ = 0.0;
    running_ = false;
    orchestrator_.reset();
}

void Simulation::onWorldReplaced() {
    cache_.clear();
    plans_.clear();
    itineraries_.clear();
    orchestrator_.reset();
    replanStats_.reset();
    time_ = 0;
    accumulator_ = 0.0;
    running_ = false;
    if (!world_.robots().empty()) {
        forceFullReplan();
    }
}

void Simulation::update(double dtSeconds) {
    orchestrator_.tick(dtSeconds, world_, cache_, *assigner_, *planner_,
                       itineraries_, plans_, time_, accumulator_,
                       running_, replanStats_);
    if (!running_) return;
    accumulator_ += dtSeconds;
    while (accumulator_ >= secondsPerStep_) {
        accumulator_ -= secondsPerStep_;
        step();
    }
}

void Simulation::step() {
    time_++;
    std::size_t longest = 0;
    for (Robot& robot : world_.robots()) {
        const auto robotIndex = static_cast<std::size_t>(robot.id);
        if (robotIndex >= plans_.size() || plans_[robotIndex].empty()) continue;

        const Path& path = plans_[robotIndex];
        longest = std::max(longest, path.size());
        robot.pos = path[std::min(static_cast<std::size_t>(time_), path.size() - 1)];
        for (Goal& goal : world_.goals()) {
            if (goal.pos == robot.pos &&
                (goal.owner == ANY_ROBOT || goal.owner == robot.id)) {
                goal.done = true;
            }
        }
    }

    if (static_cast<std::size_t>(time_) + 1 >= longest) {
        running_ = false;
    }
}

void Simulation::reset() {
    time_ = 0;
    accumulator_ = 0.0;
    running_ = false;
    world_.resetRobotsToStart();
    itineraries_.clear();
    replan(false, 0.0);
}

}  // namespace mapf
