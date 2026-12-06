// ============================================================================
// core/Types.hpp
// Types de base partagés par tout le projet. Aucune dépendance (pas de SFML).
// ============================================================================
#pragma once
#include <cstddef>
#include <functional>
#include <vector>

namespace mapf {

// Une case de la grille (x = colonne, y = ligne).
struct Cell {
    int x = 0;
    int y = 0;
    bool operator==(const Cell& o) const { return x == o.x && y == o.y; }
    bool operator!=(const Cell& o) const { return !(*this == o); }
};

// Hash pour utiliser Cell dans unordered_map / unordered_set.
struct CellHash {
    std::size_t operator()(const Cell& c) const {
        return std::hash<long long>()(((long long)c.x << 32) ^ (unsigned)c.y);
    }
};

using RobotId = int;
using GoalId  = int;
using Time    = int;   // pas de temps discret (1 pas = 1 déplacement d'une case)

// Valeur spéciale : un objectif "partagé" n'appartient à aucun robot en particulier.
constexpr RobotId ANY_ROBOT = -1;

// Un chemin = une position par pas de temps. path[t] = case occupée au temps t.
// path[0] = position de départ. Une fois arrivé, le robot reste sur path.back().
using Path = std::vector<Cell>;

inline void hashCombine(std::size_t& seed, std::size_t h) {
    seed ^= h + 0x9e3779b9 + (seed << 6) + (seed >> 2);
}

}  // namespace mapf
