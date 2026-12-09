#include "core/World.hpp"
#include <algorithm>

namespace mapf {

bool World::addRobot(Cell c) {
    if (grid_.isBlocked(c)) return false;
    if (robotAt(c).has_value()) return false;
    RobotId id = generateRobotId_();
    robots_.push_back({id, c, c});
    return true;
}

bool World::addRobotWithId(RobotId id, Cell c) {
    if (id < 0 || grid_.isBlocked(c)) return false;
    if (robotAt(c).has_value() || findRobot(id) != nullptr) return false;
    robots_.push_back({id, c, c});
    nextRobotId_ = std::max(nextRobotId_, id + 1);
    return true;
}

bool World::addGoal(Cell c, RobotId owner) {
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
    return true;
}

bool World::removeAt(Cell c) {
    bool removed = false;
    if (auto robotIdOpt = robotAt(c); robotIdOpt.has_value()) {
        RobotId robotId = *robotIdOpt;
        robots_.erase(std::remove_if(robots_.begin(), robots_.end(),
            [robotId](const Robot& r) { return r.id == robotId; }),
            robots_.end());
        removed = true;
    }
    if (auto goalIdOpt = goalAt(c); goalIdOpt.has_value()) {
        GoalId goalId = *goalIdOpt;
        goals_.erase(std::remove_if(goals_.begin(), goals_.end(),
            [goalId](const Goal& g) { return g.id == goalId; }),
            goals_.end());
        removed = true;
    }
    return removed;
}

void World::resetRobotsToStart() {
    for (Robot& robot : robots_) {
        robot.pos = robot.start;
    }
    for (Goal& goal : goals_) {
        goal.done = false;
    }
}

std::optional<RobotId> World::robotAt(Cell c) const {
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

void World::clear() {
    robots_.clear();
    goals_.clear();
    nextRobotId_ = 0;
    nextGoalId_ = 0;
    grid_.clear();
}

void World::resize(int width, int height) {
    robots_.clear();
    goals_.clear();
    nextRobotId_ = 0;
    nextGoalId_ = 0;
    grid_.resize(width, height);
}

const Robot* World::findRobot(RobotId id) const {
    for (const Robot& robot : robots_)
        if (robot.id == id) return &robot;
    return nullptr;
}

const Goal* World::findGoal(GoalId id) const {
    for (const Goal& goal : goals_)
        if (goal.id == id) return &goal;
    return nullptr;
}

}
