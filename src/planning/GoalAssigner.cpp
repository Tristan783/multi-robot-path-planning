#include "planning/GoalAssigner.hpp"
#include <limits>
#include <unordered_set>

namespace mapf {

std::vector<Assignment> GreedyAssigner::assign(const World& world) {
    std::vector<Assignment> assignements;
    std::vector<Goal> unassignedGoals;
    std::unordered_set<RobotId> unassignedRobots;
    for (const Robot& robot : world.robots()) {
        unassignedRobots.insert(robot.id);
    }
    for (const Goal& goal : world.goals()) {
        if (goal.owner != ANY_ROBOT && unassignedRobots.find(goal.owner) != unassignedRobots.end()) {
            assignements.push_back({goal.owner, goal.id});
            unassignedRobots.erase(goal.owner);
        } else {
            unassignedGoals.push_back(goal);
        }
    }
    for (const Goal& goal : unassignedGoals) {
        RobotId closestRobot = ANY_ROBOT;
        int closestDistance = std::numeric_limits<int>::max();
        for (RobotId robotId : unassignedRobots) {
            const Robot& robot = world.robots()[robotId];
            int distance = std::abs(robot.pos.x - goal.pos.x) + std::abs(robot.pos.y - goal.pos.y);
            if (distance < closestDistance) {
                closestDistance = distance;
                closestRobot = robotId;
            }
        }
        if (closestRobot != ANY_ROBOT) {
            assignements.push_back({closestRobot, goal.id});
            unassignedRobots.erase(closestRobot);
        }
    }
    return assignements;
}

}  // namespace mapf
