#include "planning/GoalAssigner.hpp"

namespace mapf {

std::vector<Assignment> GreedyAssigner::assign(const World& world) {
    // TODO : voir les règles dans le .hpp.
    //  - Ignorer les goals déjà done.
    //  - Un robot ne reçoit qu'un objectif à la fois (pour commencer).
    //  - Que faire s'il y a plus d'objectifs que de robots ? (file d'attente -> replanif plus tard)
    (void)world;
    return {};
}

}  // namespace mapf
