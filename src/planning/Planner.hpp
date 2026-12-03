// ============================================================================
// planning/Planner.hpp
// Interface commune à tous les algorithmes de planification multi-robots.
// L'UI et la simulation ne connaissent que cette interface -> tu peux
// brancher plusieurs algos et les comparer :
//    PrioritizedPlanner (simple, rapide, incomplet)  <- commence par celui-là
//    CBSPlanner         (Conflict-Based Search, optimal) <- défi suivant
// ============================================================================
#pragma once
#include <vector>
#include "core/World.hpp"
#include "planning/GoalAssigner.hpp"

namespace mapf {

class Planner {
public:
    virtual ~Planner() = default;

    // Retourne un chemin par robot (indexé par RobotId), sans collision.
    // Un robot sans affectation reçoit un chemin d'un seul élément (il reste sur place).
    virtual std::vector<Path> plan(const World& world,
                                   const std::vector<Assignment>& assignments) = 0;
};

}  // namespace mapf
