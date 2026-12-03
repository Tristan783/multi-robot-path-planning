// ============================================================================
// planning/PrioritizedPlanner.hpp
// Planification prioritaire : on planifie les robots un par un dans un ordre
// de priorité ; chaque robot évite les chemins déjà réservés par les précédents.
//   for robot in ordre_de_priorité:
//       path = spaceTimeAStar(..., reservations)
//       reservations.reservePath(path)
// Limite : pas toujours de solution selon l'ordre (essayer d'autres ordres).
// ============================================================================
#pragma once
#include "planning/Planner.hpp"

namespace mapf {

class PrioritizedPlanner : public Planner {
public:
    std::vector<Path> plan(const World& world,
                           const std::vector<Assignment>& assignments) override;
};

}  // namespace mapf
