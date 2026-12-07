// ============================================================================
// core/DistanceCache.hpp
// Un champ de distances (BFS) par objectif : field[g][index_case] = distance
// du plus court chemin case -> objectif, ou INF si inaccessible / mur.
//
// Mis à jour uniquement sur demande (ensureUpToDate, ex: touche R).
// Chaque champ a un curseur dans le journal de murs de Grid.
// ============================================================================
#pragma once
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <vector>
#include "core/Grid.hpp"
#include "core/Types.hpp"
#include "core/World.hpp"

namespace mapf {

class DistanceCache {
public:
    using Dist = std::uint16_t;
    static constexpr Dist INF = 0x7FFF;
    
    void ensureUpToDate(World& world);

    Dist distance(GoalId g, Cell c, const Grid& grid) const;

    const std::vector<Dist>* field(GoalId g) const;

private:
    struct Field {
        Cell pos{};                    // position de l'objectif au calcul
        std::vector<Dist> dist;
        std::size_t cursor = 0;        // position dans le journal de Grid
        bool valid = false;            // false => BFS complet obligatoire
    };

    static void fullBfs(const Grid& grid, Field& f);

    // >>> À IMPLÉMENTER (Ramalingam-Reps par lots) <<<
    // `changes` = changements de murs depuis f.cursor. L'état de la grille est
    // déjà l'état FINAL (dédupliquer les cases, lire grid.isBlocked()).
    // En attendant, retombe sur fullBfs. Voir DistanceCache.cpp.
    static void incrementalUpdate(const Grid& grid, Field& f,
                                  const std::vector<WallChange>& changes);

    std::unordered_map<GoalId, Field> fields_;
};

}  // namespace mapf