#include "planning/PrioritizedPlanner.hpp"
#include "planning/AStar.hpp"
#include "planning/ReservationTable.hpp"

namespace mapf {

std::vector<Path> PrioritizedPlanner::plan(const World& world,
                                           const std::vector<Assignment>& assignments) {
    // DONE :
    //  1. result[robotId] = {pos du robot} par défaut (reste sur place).
    //  2. Choisir un ordre de priorité (par id ? par distance au but ?).
    //  3. Pour chaque robot avec une affectation : A* espace-temps puis reservePath.
    //  4. Les robots SANS affectation doivent aussi réserver leur case (ils bloquent !).
    //  5. Si A* échoue : stratégie ? (changer l'ordre, signaler l'échec dans l'UI...)

    // print to debug
    
    std::vector<Path> result(world.robots().size());
    ReservationTable reservations;
    for (const Assignment& assignment : assignments) {
        const Robot& robot = world.robots()[assignment.robot];
        const Goal& goal = world.goals()[assignment.goal];
        std::optional<Path> path = spaceTimeAStar(world.grid(), robot.pos, goal.pos, reservations, 1000);
        if (!path) {
            Path stay = {robot.pos};
            result[assignment.robot] = stay;
            reservations.reservePath(stay);
        } else {
            result[assignment.robot] = *path;
            reservations.reservePath(*path);
        }
    }
    return result;

}

}  // namespace mapf
