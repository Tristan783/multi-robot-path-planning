// ============================================================================
// core/World.hpp
// L'état "statique" du problème : grille + robots + objectifs.
// C'est ce que l'éditeur visuel modifie et ce que les planners lisent.
// ============================================================================
#pragma once
#include <optional>
#include <vector>
#include "core/Grid.hpp"
#include "core/Types.hpp"

namespace mapf {

struct Robot {
    RobotId id = 0;
    Cell start;      // position initiale (pour pouvoir faire "reset")
    Cell pos;        // position courante (mise à jour par la simulation)
};

struct Goal {
    GoalId id = 0;
    Cell pos;
    RobotId owner = ANY_ROBOT;   // ANY_ROBOT = n'importe quel robot ; sinon robot dédié
    bool done = false;           // atteint ?
    bool isShared() const { return owner == ANY_ROBOT; }
};

class World {
public:
    World(int width, int height) : grid_(width, height) {}

    Grid& grid()             { return grid_; }
    const Grid& grid() const { return grid_; }

    const std::vector<Robot>& robots() const { return robots_; }
    const std::vector<Goal>&  goals()  const { return goals_; }
    std::vector<Robot>& robots() { return robots_; }
    std::vector<Goal>&  goals()  { return goals_; }

    // --- édition (appelée par l'UI) ---
    // Retourne false si la case est bloquée / déjà occupée.
    bool addRobot(Cell c);
    bool addGoal(Cell c, RobotId owner = ANY_ROBOT);
    void removeAt(Cell c);                 // enlève robot/objectif sur cette case
    void resetRobotsToStart();             // remet pos = start, goals.done = false

    // --- requêtes ---
    std::optional<RobotId> robotAt(Cell c) const;
    std::optional<GoalId>  goalAt(Cell c) const;

private:
    Grid grid_;
    std::vector<Robot> robots_;
    std::vector<Goal>  goals_;
    RobotId nextRobotId_ = 0;
    GoalId nextGoalId_  = 0;
    RobotId generateRobotId_() { return nextRobotId_++; }
    GoalId generateGoalId_()  { return nextGoalId_++; }
};

}  // namespace mapf
