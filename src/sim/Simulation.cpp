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
    // DONE : appeler assigner_->assign(world_) puis planner_->plan(world_, assignments).
    //        Stocker dans plans_, remettre time_ = 0 (ou gérer un replan "en cours de route" :
    //        les chemins doivent alors partir de la position COURANTE des robots).
    std::vector<Assignment> assignment = assigner_->assign(world_);
    plans_ = planner_->plan(world_, assignment);
    time_ = 0;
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
    // DONE :
    //  - time_++
    //  - pour chaque robot : pos = plans_[id][min(time_, taille-1)]
    //  - marquer un Goal comme done si un robot autorisé est dessus
    //  - (bonus) détecter la fin : tous les goals done -> running_ = false
    time_++;
    for (const Robot& robot : world_.robots()) {
        const auto robotIndex = static_cast<std::size_t>(robot.id);
        if (robotIndex < plans_.size()) {
            const Path& path = plans_[robotIndex];
            if (path.empty()) {
                continue;
            }
            const auto stepIndex = static_cast<std::size_t>(time_);
            const auto pathIndex = std::min(stepIndex, path.size() - 1);
            world_.robots()[robotIndex].pos = path[pathIndex];
            const Cell position = path[pathIndex];
            if (std::optional<GoalId> goalId = world_.goalAt(position)) {
                Goal& goal = world_.goals()[*goalId];
                if (goal.owner == ANY_ROBOT || goal.owner == robot.id) {
                    goal.done = true;
                }
            }
        }
    }

    if (std::all_of(world_.goals().begin(), world_.goals().end(),
                    [](const Goal& goal) { return goal.done; })) {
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
