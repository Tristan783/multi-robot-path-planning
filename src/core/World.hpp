#pragma once
#include <optional>
#include <vector>
#include "core/Grid.hpp"
#include "core/Types.hpp"

namespace mapf {

struct Robot {
    RobotId id = 0;
    Cell start;
    Cell pos;
};

struct Goal {
    GoalId id = 0;
    Cell pos;
    RobotId owner = ANY_ROBOT;
    bool done = false;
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

    bool addRobot(Cell c);
    bool addRobotWithId(RobotId id, Cell c);
    bool addGoal(Cell c, RobotId owner = ANY_ROBOT);
    bool removeAt(Cell c);
    void resetRobotsToStart();
    void resize(int width, int height);

    std::optional<RobotId> robotAt(Cell c) const;
    std::optional<GoalId>  goalAt(Cell c) const;

    const Robot* findRobot(RobotId id) const;
    const Goal*  findGoal(GoalId id) const;

    void clear();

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
