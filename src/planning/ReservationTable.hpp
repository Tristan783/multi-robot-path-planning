// ============================================================================
// planning/ReservationTable.hpp
// Mémorise les (case, temps) déjà "réservés" par les robots déjà planifiés.
// Sert à éviter les collisions entre robots dans la planification prioritaire.
//
// Deux types de conflits à gérer :
//   - Conflit de sommet : deux robots sur la même case au même temps t.
//   - Conflit d'arête   : deux robots qui s'échangent leurs cases (swap) entre t et t+1.
// Penser aussi : un robot arrivé à son but RESTE sur sa case indéfiniment ->
// il bloque cette case pour tous les temps >= t_arrivée.
// ============================================================================
#pragma once
#include <unordered_set>
#include "core/Types.hpp"

namespace mapf {

class ReservationTable {
public:
    // Réserve tout le chemin (y compris l'attente infinie sur la dernière case).
    void reservePath(const Path& path);

    // Est-ce que `c` est libre au temps `t` ?
    bool isVertexFree(Cell c, Time t) const;

    // Est-ce que le mouvement from(t) -> to(t+1) est autorisé (pas de swap) ?
    bool isEdgeFree(Cell from, Cell to, Time t) const;

    void clear();

private:
    // TODO : choisir la structure de données.
    // Idée : unordered_set de clés (x, y, t) pour les sommets,
    //        et un autre pour les arêtes (x1, y1, x2, y2, t).
    //        + une map Cell -> temps à partir duquel la case est occupée "pour toujours".
};

}  // namespace mapf
