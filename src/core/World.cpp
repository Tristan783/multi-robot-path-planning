#include "core/World.hpp"

namespace mapf {

bool World::addRobot(Cell c) {
    // TODO : refuser si c est bloquée ou occupée par un autre robot.
    //        Sinon créer un Robot avec id = robots_.size(), start = pos = c.
    if (grid_.isBlocked(c)) return false;
    if (robotAt(c).has_value()) return false;
    RobotId id = generateRobotId_();
    robots_.push_back({id, c, c});
    return false;
}

bool World::addGoal(Cell c, RobotId owner) {
    // TODO : refuser si c bloquée ou déjà un objectif. Vérifier que owner existe
    //        (ou vaut ANY_ROBOT). Ajouter le Goal.
    if (grid_.isBlocked(c)) return false;
    if (goalAt(c).has_value()) return false;
    if (owner != ANY_ROBOT) {
        bool ownerExists = false;
        for (const Robot& robot : robots_) {
            if (robot.id == owner) {
                ownerExists = true;
                break;
            }
        }
        if (!ownerExists) return false;
    }
    GoalId id = generateGoalId_();
    goals_.push_back({id, c, owner, false});
    return false;
}

void World::removeAt(Cell c) {
    // TODO : supprimer robot et/ou objectif présent sur c.
    //        Attention : si tu supprimes un robot, les ids changent -> à réfléchir
    //        (renuméroter ? ou ids stables ?). Les objectifs dédiés pointent dessus.
    if (robotAt(c).has_value()) {
        RobotId robotId = robotAt(c).value();
        robots_.erase(std::remove_if(robots_.begin(), robots_.end(),
            [robotId](const Robot& r) { return r.id == robotId; }),
            robots_.end());
    }
    if (goalAt(c).has_value()) {
        GoalId goalId = goalAt(c).value();
        goals_.erase(std::remove_if(goals_.begin(), goals_.end(),
            [goalId](const Goal& g) { return g.id == goalId; }),
            goals_.end());
    }
}

void World::resetRobotsToStart() {
    // TODO : pour chaque robot pos = start ; pour chaque goal done = false.
    for (Robot& robot : robots_) {
        robot.pos = robot.start;
    }
    for (Goal& goal : goals_) {
        goal.done = false;
    }
}

std::optional<RobotId> World::robotAt(Cell c) const {
    // TODO
    for (const Robot& robot : robots_) {
        if (robot.pos == c) {
            return robot.id;
        }
    }
    return std::nullopt;
}

std::optional<GoalId> World::goalAt(Cell c) const {
    for (const Goal& goal : goals_) {
        if (goal.pos == c) {
            return goal.id;
        }
    }
    return std::nullopt;
}

}  // namespace mapf
