#include "sim/Simulation.hpp"
#include "planning/PrioritizedPlanner.hpp"

namespace mapf {

Simulation::Simulation(World& world)
    : world_(world),
      assigner_(std::make_unique<GreedyAssigner>()),
      planner_(std::make_unique<PrioritizedPlanner>()) {}

void Simulation::replan() {
    // TODO : appeler assigner_->assign(world_) puis planner_->plan(world_, assignments).
    //        Stocker dans plans_, remettre time_ = 0 (ou gérer un replan "en cours de route" :
    //        les chemins doivent alors partir de la position COURANTE des robots).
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
    // TODO :
    //  - time_++
    //  - pour chaque robot : pos = plans_[id][min(time_, taille-1)]
    //  - marquer un Goal comme done si un robot autorisé est dessus
    //  - (bonus) détecter la fin : tous les goals done -> running_ = false
}

void Simulation::reset() {
    time_ = 0;
    accumulator_ = 0.0;
    running_ = false;
    world_.resetRobotsToStart();
}

}  // namespace mapf
