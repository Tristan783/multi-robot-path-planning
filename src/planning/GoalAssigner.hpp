// ============================================================================
// planning/GoalAssigner.hpp
// Décide QUELS objectifs chaque robot visite, et DANS QUEL ORDRE.
// Séparé de la planification de chemin. Les distances viennent du DistanceCache.
//
// Règles du projet :
//   - Objectif dédié (owner != ANY_ROBOT) -> uniquement ce robot.
//   - Objectif partagé (owner == ANY_ROBOT) -> n'importe quel robot libre.
//   - Objectif inatteignable -> il n'apparaît dans aucun itinéraire.
// Algo : insertion gloutonne puis recherche locale (heuristique, pas optimal).
//   On minimise d'abord l'itinéraire le plus long, puis la distance totale.
// ============================================================================
#pragma once
#include <vector>
#include "core/DistanceCache.hpp"
#include "core/World.hpp"

namespace mapf {

struct Itinerary {
    RobotId robot = 0;
    std::vector<GoalId> goals;   // dans l'ordre de visite (peut être vide)
    int estimatedLength = 0;     // nombre de pas, sans compter les autres robots
};

class GoalAssigner {
public:
    virtual ~GoalAssigner() = default;
    // Un itinéraire par robot. `cache` doit être à jour (ensureUpToDate).
    virtual std::vector<Itinerary> assign(const World& world,
                                          const DistanceCache& cache) = 0;
};

class GreedyAssigner : public GoalAssigner {
public:
    std::vector<Itinerary> assign(const World& world,
                                  const DistanceCache& cache) override;
};

}  // namespace mapf
