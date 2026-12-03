// ============================================================================
// planning/GoalAssigner.hpp
// Décide QUEL robot va vers QUEL objectif. Séparé de la planification de chemin.
//
// Règles du projet :
//   - Objectif dédié (owner != ANY_ROBOT) -> uniquement ce robot.
//   - Objectif partagé (owner == ANY_ROBOT) -> n'importe quel robot libre.
// Pistes d'algos :
//   v1 : glouton (dédiés d'abord, puis pour chaque objectif partagé le robot libre le plus proche)
//   v2 : algorithme hongrois (affectation optimale, coût total minimal)
// ============================================================================
#pragma once
#include <vector>
#include "core/World.hpp"

namespace mapf {

struct Assignment {
    RobotId robot;
    GoalId  goal;
};

class GoalAssigner {
public:
    virtual ~GoalAssigner() = default;
    virtual std::vector<Assignment> assign(const World& world) = 0;
};

class GreedyAssigner : public GoalAssigner {
public:
    std::vector<Assignment> assign(const World& world) override;
};

}  // namespace mapf
