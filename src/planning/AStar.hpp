// ============================================================================
// planning/AStar.hpp
// A* "espace-temps" pour UN seul robot.
//   État de recherche = (case, temps). Actions = 4 déplacements + attendre.
//   Heuristique = distance de Manhattan jusqu'au but (admissible sur grille 4-connexe).
//   Il consulte la ReservationTable pour éviter les robots déjà planifiés.
// Pour apprendre : commence par un A* classique (sans temps), puis ajoute la dimension temps.
// ============================================================================
#pragma once
#include <optional>
#include "core/Grid.hpp"
#include "core/Types.hpp"
#include "planning/ReservationTable.hpp"

namespace mapf {

// Renvoie le chemin start->goal (path[0] = start), ou nullopt si introuvable
// avant maxTime (sans limite de temps, la recherche pourrait ne jamais finir).
std::optional<Path> spaceTimeAStar(const Grid& grid,
                                   Cell start,
                                   Cell goal,
                                   const ReservationTable& reservations,
                                   Time maxTime);

int manhattan(Cell a, Cell b);

}  // namespace mapf
