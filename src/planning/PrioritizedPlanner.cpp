#include "planning/PrioritizedPlanner.hpp"
#include "planning/AStar.hpp"
#include "planning/ReservationTable.hpp"

namespace mapf {

std::vector<Path> PrioritizedPlanner::plan(const World& world,
                                           const std::vector<Assignment>& assignments) {
    // TODO :
    //  1. result[robotId] = {pos du robot} par défaut (reste sur place).
    //  2. Choisir un ordre de priorité (par id ? par distance au but ?).
    //  3. Pour chaque robot avec une affectation : A* espace-temps puis reservePath.
    //  4. Les robots SANS affectation doivent aussi réserver leur case (ils bloquent !).
    //  5. Si A* échoue : stratégie ? (changer l'ordre, signaler l'échec dans l'UI...)
    (void)assignments;
    std::vector<Path> result(world.robots().size());
    for (const Robot& r : world.robots()) result[r.id] = {r.pos};
    return result;
}

}  // namespace mapf
