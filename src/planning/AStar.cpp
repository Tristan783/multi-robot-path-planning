#include "planning/AStar.hpp"
#include <cstdlib>

namespace mapf {

int manhattan(Cell a, Cell b) {
    return std::abs(a.x - b.x) + std::abs(a.y - b.y);
}

std::optional<Path> spaceTimeAStar(const Grid& grid, Cell start, Cell goal,
                                   const ReservationTable& reservations, Time maxTime) {
    // TODO :
    //  1. Noeud = {cell, t, g, f, parent}. File de priorité (std::priority_queue) sur f = g + h.
    //  2. Ensemble des états visités : (cell, t).
    //  3. Expansion : pour chaque voisin + "attendre" :
    //       - vérifier reservations.isVertexFree(next, t+1)
    //       - vérifier reservations.isEdgeFree(cur, next, t)
    //  4. Arrêt : quand cell == goal ET que le robot peut y rester (pas de réservation future
    //     sur cette case). Sinon un autre robot pourrait lui passer dessus plus tard.
    //  5. Reconstruire le chemin via les parents.
    (void)grid; (void)start; (void)goal; (void)reservations; (void)maxTime;
    return std::nullopt;
}

}  // namespace mapf
