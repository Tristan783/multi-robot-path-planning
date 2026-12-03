// ============================================================================
// core/Grid.hpp
// La carte : grille 2D 4-connexe avec des cases libres ou des obstacles.
// Ne connaît NI les robots NI les objectifs (c'est le rôle de World).
// ============================================================================
#pragma once
#include <algorithm>
#include <cstdint>
#include <vector>
#include "core/Types.hpp"

namespace mapf {

class Grid {
public:
    Grid(int width, int height);

    int width() const  { return width_; }
    int height() const { return height_; }

    bool inBounds(Cell c) const;
    bool isBlocked(Cell c) const;          // hors-grille compte comme bloqué
    void setBlocked(Cell c, bool blocked);
    void clear();                          // enlève tous les obstacles

    // Voisins accessibles (haut/bas/gauche/droite, libres, dans la grille).
    // NB : l'action "attendre sur place" est gérée par le planner, pas ici.
    std::vector<Cell> neighbors(Cell c) const;

private:
    int index(Cell c) const { return c.y * width_ + c.x; }

    int width_;
    int height_;
    std::vector<std::uint8_t> blocked_;    // 0 = libre, 1 = obstacle
};

}  // namespace mapf
