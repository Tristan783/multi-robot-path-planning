// ============================================================================
// core/DistanceCache.hpp
// Un champ de distances (BFS) par objectif : field[g][index_case] = distance
// du plus court chemin case -> objectif, ou INF si inaccessible / mur.
//
// Supporte la mise à jour complète, sélective par objectif, ou bornée par un
// budget temps. Chaque champ a son propre curseur dans le journal de Grid.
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
    void ensureGoalUpToDate(GoalId id, World& world);
    void ensureGoalsUpToDate(const std::vector<GoalId>& ids, World& world);
    std::size_t updateWithinBudget(World& world,
                                   const std::vector<GoalId>& priorityGoals,
                                   double budgetMs);

    std::size_t staleGoalCount(const World& world) const;
    int estimateShortcutGain(Cell reopenedCell, const Grid& grid) const;
    void clear() { fields_.clear(); }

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

    // Mise à jour incrémentale par lots (Ramalingam-Reps) à partir des
    // changements depuis f.cursor, avec repli sur fullBfs si >30 % de la
    // grille est invalidée.
    static void incrementalUpdate(const Grid& grid, Field& f,
                                  const std::vector<WallChange>& changes);

    void pruneInactiveFields(const World& world);
    void updateSingleField(const Grid& grid, const Goal& g,
                           std::vector<WallChange>& scratch);
    void trimJournal(Grid& grid) const;
    bool isFieldStale(const Goal& g, std::size_t journalEnd) const;

    std::unordered_map<GoalId, Field> fields_;
};

}  // namespace mapf
