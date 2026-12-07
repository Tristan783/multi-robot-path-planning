#include "sim/Simulation.hpp"
#include "planning/PrioritizedPlanner.hpp"

#include <algorithm>
#include <cstddef>

namespace mapf {

Simulation::Simulation(World& world)
    : world_(world),
      assigner_(std::make_unique<GreedyAssigner>()),
      planner_(std::make_unique<PrioritizedPlanner>()) {}

void Simulation::replan() {
    cache_.ensureUpToDate(world_);
    const std::vector<Itinerary> itineraries =
        assigner_->assign(world_, cache_);
    plans_ = planner_->plan(world_, itineraries, cache_);
    time_ = 0;
    accumulator_ = 0.0;
}

void Simulation::invalidatePlans() {
    plans_.clear();
    time_ = 0;
    accumulator_ = 0.0;
    running_ = false;
}

void Simulation::update(double dtSeconds) {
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
    replan();
}

}
