#include "core/DistanceCache.hpp"
#include <algorithm>
#include <cassert>
#include <functional>
#include <queue>
#include <utility>

namespace mapf {

namespace {

template <typename F>
void forNeighbors(int idx, int w, int h, F&& fn) {
    const int x = idx % w;
    const int y = idx / w;
    if (x > 0)     fn(idx - 1);
    if (x < w - 1) fn(idx + 1);
    if (y > 0)     fn(idx - w);
    if (y < h - 1) fn(idx + w);
}

} // namespace


void DistanceCache::fullBfs(const Grid& grid, Field& f) {
    const int w = grid.width();
    const int h = grid.height();
    f.dist.assign(static_cast<std::size_t>(grid.cellCount()), INF);

    if (grid.isBlocked(f.pos)) return;     // objectif sur un mur : tout reste INF

    std::vector<int> queue;                // file FIFO = vecteur + tête
    queue.reserve(f.dist.size());
    const int src = grid.indexOf(f.pos);
    f.dist[src] = 0;
    queue.push_back(src);

    for (std::size_t head = 0; head < queue.size(); ++head) {
        const int cur = queue[head];
        const Dist next = static_cast<Dist>(f.dist[cur] + 1);
        forNeighbors(cur, w, h, [&](int n) {
            if (grid.isBlockedIndex(n) || f.dist[n] != INF) return;
            f.dist[n] = next;
            queue.push_back(n);
        });
    }
}


void DistanceCache::incrementalUpdate(const Grid& grid, Field& f,
                                      const std::vector<WallChange>& changes) {
    using Entry   = std::pair<Dist, int>;
    using MinHeap = std::priority_queue<Entry, std::vector<Entry>, std::greater<Entry>>;

    const int w = grid.width();
    const int h = grid.height();
    std::vector<Dist>& dist = f.dist;

    std::vector<int> touched;
    touched.reserve(changes.size());
    for (const WallChange& wc : changes) touched.push_back(grid.indexOf(wc.cell));
    std::sort(touched.begin(), touched.end());
    touched.erase(std::unique(touched.begin(), touched.end()), touched.end());

    std::vector<Entry> newWalls;
    std::vector<int> reopened;
    for (int i : touched) {
        if (grid.isBlockedIndex(i)) {
            if (dist[i] != INF) {
                newWalls.emplace_back(dist[i], i);
                dist[i] = INF;
            }
        } else if (dist[i] == INF) {
            reopened.push_back(i);
        }
    }

    // --- Phase 1 : invalidation --------------------------------------------
    // Une case v est orpheline si aucun voisin n'a (encore) la distance dist[v]-1.
    // On traite par ancienne distance croissante : quand on décide de v, tous
    // ses supporteurs potentiels (distance plus petite) sont déjà tranchés.
    MinHeap candidates;
    std::vector<int> invalidated;
    const std::size_t limit = dist.size() * 3 / 10;   // seuil de repli : 30 %

    // Pousse les voisins qui s'appuyaient (peut-être) sur une case d'ancienne
    // distance oldD, maintenant disparue.
    auto pushDependants = [&](int idx, Dist oldD) {
        forNeighbors(idx, w, h, [&](int n) {
            if (dist[n] != INF && dist[n] == oldD + 1) candidates.emplace(dist[n], n);
        });
    };

    for (const Entry& e : newWalls) pushDependants(e.second, e.first);

    while (!candidates.empty()) {
        const Entry e = candidates.top();
        candidates.pop();
        const Dist d = e.first;
        const int v  = e.second;
        if (dist[v] != d) continue;         // déjà invalidée

        bool supported = false;
        forNeighbors(v, w, h, [&](int n) {
            if (dist[n] != INF && dist[n] + 1 == d) supported = true;
        });
        if (supported) continue;

        dist[v] = INF;
        invalidated.push_back(v);
        if (invalidated.size() > limit) {   // trop de dégâts : BFS complet moins cher
            fullBfs(grid, f);
            return;
        }
        pushDependants(v, d);
    }

    // --- Phase 2 : relaxation ----------------------------------------------
    // Graines : les voisins valides de toute case invalidée ou rouverte, et
    // l'objectif lui-même s'il vient d'être libéré.
    MinHeap open;

    const int src = grid.indexOf(f.pos);
    if (!grid.isBlockedIndex(src) && dist[src] != 0) {
        dist[src] = 0;
        open.emplace(Dist{0}, src);
    }

    auto seedFromNeighbors = [&](int c) {
        forNeighbors(c, w, h, [&](int n) {
            if (!grid.isBlockedIndex(n) && dist[n] != INF) open.emplace(dist[n], n);
        });
    };
    for (int c : invalidated) seedFromNeighbors(c);
    for (int c : reopened)    seedFromNeighbors(c);

    // Dijkstra à pas unitaire : on ne propage que si c'est strictement meilleur.
    while (!open.empty()) {
        const Entry e = open.top();
        open.pop();
        const Dist d = e.first;
        const int u  = e.second;
        if (dist[u] != d) continue;         // entrée périmée
        const Dist next = static_cast<Dist>(d + 1);
        forNeighbors(u, w, h, [&](int n) {
            if (!grid.isBlockedIndex(n) && next < dist[n]) {
                dist[n] = next;
                open.emplace(next, n);
            }
        });
    }
}

// ---------------------------------------------------------------------------
// Plomberie.
// ---------------------------------------------------------------------------
void DistanceCache::ensureUpToDate(World& world) {
    Grid& grid = world.grid();
    assert(grid.cellCount() < INF && "grille trop grande pour uint16_t");

    // 1. Supprimer les champs des objectifs qui n'existent plus.
    for (auto it = fields_.begin(); it != fields_.end();) {
        const GoalId id = it->first;
        const bool exists = std::any_of(world.goals().begin(), world.goals().end(),
                                        [id](const Goal& g) { return g.id == id; });
        it = exists ? std::next(it) : fields_.erase(it);
    }

    // 2. Créer / recalculer / mettre à jour les champs des objectifs présents.
    std::vector<WallChange> changes;
    const std::size_t end = grid.journalEnd();
    for (const Goal& g : world.goals()) {
        Field& f = fields_[g.id];          // crée un champ invalide si absent

        if (f.valid && (f.pos.x != g.pos.x || f.pos.y != g.pos.y))
            f.valid = false;               // objectif déplacé

        if (!f.valid) {
            f.pos = g.pos;
            fullBfs(grid, f);
            f.valid = true;
        } else if (f.cursor != end) {
            if (grid.changesSince(f.cursor, changes)) {
                incrementalUpdate(grid, f, changes);
#ifndef NDEBUG
                // Filet de sécurité : l'incrémental doit égaler le BFS complet.
                Field ref;
                ref.pos = f.pos;
                fullBfs(grid, ref);
                assert(ref.dist == f.dist && "incremental != full BFS");
#endif
            } else {
                fullBfs(grid, f);          // journal tronqué : on repart de zéro
            }
        }
        f.cursor = end;
    }

    // 3. Tronquer le journal : tous les champs sont maintenant à `end`.
    grid.trimBefore(end);
}

DistanceCache::Dist DistanceCache::distance(GoalId g, Cell c, const Grid& grid) const {
    const auto it = fields_.find(g);
    if (it == fields_.end() || !grid.inBounds(c)) return INF;
    return it->second.dist[static_cast<std::size_t>(grid.indexOf(c))];
}

const std::vector<DistanceCache::Dist>* DistanceCache::field(GoalId g) const {
    const auto it = fields_.find(g);
    return it == fields_.end() ? nullptr : &it->second.dist;
}

}  // namespace mapf