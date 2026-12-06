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
#include <cstddef>
#include <unordered_set>
#include <unordered_map>
#include <functional>
#include "core/Types.hpp"



namespace mapf {

struct NodeKey {
    Cell cell;
    Time t;

    bool operator==(const NodeKey& other) const {
        return cell == other.cell && t == other.t;
    }
};

struct NodeHash {
    std::size_t operator()(const NodeKey& node) const {
        std::size_t seed = 0;
        hashCombine(seed, CellHash{}(node.cell));
        hashCombine(seed, std::hash<Time>{}(node.t));
        return seed;
    }
};

struct EdgeKey {
    Cell cell1;
    Cell cell2;
    Time t;

    bool operator==(const EdgeKey& other) const {
        return cell1 == other.cell1 && cell2 == other.cell2 && t == other.t;
    }
};

struct EdgeHash {
    std::size_t operator()(const EdgeKey& edge) const {
        std::size_t seed = 0;
        hashCombine(seed, CellHash{}(edge.cell1));
        hashCombine(seed, CellHash{}(edge.cell2));
        hashCombine(seed, std::hash<Time>{}(edge.t));
        return seed;
    }
};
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
    // DONE : choisir la structure de données.
    // Idée : unordered_set de clés (x, y, t) pour les sommets,
    //        et un autre pour les arêtes (x1, y1, x2, y2, t).
    //        + une map Cell -> temps à partir duquel la case est occupée "pour toujours".
    std::unordered_set<NodeKey, NodeHash> nodes_;
    std::unordered_set<EdgeKey, EdgeHash> edges_;
    std::unordered_map<Cell, Time, CellHash> occupied_;
};

}  // namespace mapf
