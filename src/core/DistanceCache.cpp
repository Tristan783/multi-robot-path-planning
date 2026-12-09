#include "core/DistanceCache.hpp"
#include <algorithm>
#include <cassert>
#include <chrono>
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
// Plomberie sélective par objectif.
// ---------------------------------------------------------------------------
void DistanceCache::pruneInactiveFields(const World& world) {
    for (auto it = fields_.begin(); it != fields_.end();) {
        const Goal* g = world.findGoal(it->first);
        const bool keep = (g != nullptr && !g->done);
        it = keep ? std::next(it) : fields_.erase(it);
    }
}

bool DistanceCache::isFieldStale(const Goal& g, std::size_t journalEnd) const {
    if (g.done) return false;
    const auto it = fields_.find(g.id);
    if (it == fields_.end()) return true;
    const Field& f = it->second;
    if (!f.valid || f.pos != g.pos) return true;
    return f.cursor != journalEnd;
}

void DistanceCache::updateSingleField(const Grid& grid, const Goal& g,
                                      std::vector<WallChange>& scratch) {
    assert(grid.cellCount() < INF && "grille trop grande pour uint16_t");
    const std::size_t end = grid.journalEnd();
    Field& f = fields_[g.id];

    if (f.valid && f.pos != g.pos) {
        f.valid = false;
    }

    if (!f.valid) {
        f.pos = g.pos;
        fullBfs(grid, f);
        f.valid = true;
    } else if (f.cursor != end) {
        if (grid.changesSince(f.cursor, scratch)) {
            incrementalUpdate(grid, f, scratch);
        } else {
            fullBfs(grid, f);
        }
    }
    f.cursor = end;
}

void DistanceCache::trimJournal(Grid& grid) const {
    std::size_t minCursor = grid.journalEnd();
    for (const auto& [id, f] : fields_) {
        (void)id;
        if (f.valid) {
            minCursor = std::min(minCursor, f.cursor);
        }
    }
    grid.trimBefore(minCursor);
}

void DistanceCache::ensureUpToDate(World& world) {
    Grid& grid = world.grid();
    pruneInactiveFields(world);

    std::vector<WallChange> scratch;
    for (const Goal& g : world.goals()) {
        if (!g.done) {
            updateSingleField(grid, g, scratch);
        }
    }
    trimJournal(grid);
}

void DistanceCache::ensureGoalUpToDate(GoalId id, World& world) {
    Grid& grid = world.grid();
    pruneInactiveFields(world);

    if (const Goal* g = world.findGoal(id); g != nullptr && !g->done) {
        std::vector<WallChange> scratch;
        updateSingleField(grid, *g, scratch);
    }
    trimJournal(grid);
}

void DistanceCache::ensureGoalsUpToDate(const std::vector<GoalId>& ids, World& world) {
    Grid& grid = world.grid();
    pruneInactiveFields(world);

    std::vector<WallChange> scratch;
    for (GoalId id : ids) {
        if (const Goal* g = world.findGoal(id); g != nullptr && !g->done) {
            updateSingleField(grid, *g, scratch);
        }
    }
    trimJournal(grid);
}

std::size_t DistanceCache::updateWithinBudget(World& world,
                                              const std::vector<GoalId>& priorityGoals,
                                              double budgetMs) {
    Grid& grid = world.grid();
    pruneInactiveFields(world);

    const std::size_t end = grid.journalEnd();
    const auto start = std::chrono::steady_clock::now();
    std::vector<WallChange> scratch;
    std::size_t updated = 0;

    auto budgetExhausted = [&]() {
        if (updated == 0) return false;
        const auto now = std::chrono::steady_clock::now();
        const double ms = std::chrono::duration<double, std::milli>(now - start).count();
        return ms >= budgetMs;
    };

    for (GoalId id : priorityGoals) {
        if (budgetExhausted()) break;
        const Goal* g = world.findGoal(id);
        if (g != nullptr && isFieldStale(*g, end)) {
            updateSingleField(grid, *g, scratch);
            ++updated;
        }
    }

    if (!budgetExhausted()) {
        for (const Goal& g : world.goals()) {
            if (budgetExhausted()) break;
            if (isFieldStale(g, end)) {
                updateSingleField(grid, g, scratch);
                ++updated;
            }
        }
    }

    trimJournal(grid);
    return staleGoalCount(world);
}

std::size_t DistanceCache::staleGoalCount(const World& world) const {
    const std::size_t end = world.grid().journalEnd();
    std::size_t count = 0;
    for (const Goal& g : world.goals()) {
        if (isFieldStale(g, end)) ++count;
    }
    return count;
}

int DistanceCache::estimateShortcutGain(Cell reopenedCell, const Grid& grid) const {
    if (!grid.inBounds(reopenedCell) || grid.isBlocked(reopenedCell)) return 0;

    const Cell neighbors[4] = {
        {reopenedCell.x - 1, reopenedCell.y},
        {reopenedCell.x + 1, reopenedCell.y},
        {reopenedCell.x, reopenedCell.y - 1},
        {reopenedCell.x, reopenedCell.y + 1},
    };

    int maxGain = 0;
    for (const auto& [id, f] : fields_) {
        (void)id;
        if (!f.valid) continue;

        Dist minD = INF;
        Dist maxD = 0;
        int finiteCount = 0;
        bool hasInfNeighbor = false;

        for (const Cell& n : neighbors) {
            if (grid.isBlocked(n)) continue;
            const Dist d = f.dist[static_cast<std::size_t>(grid.indexOf(n))];
            if (d < INF) {
                minD = std::min(minD, d);
                maxD = std::max(maxD, d);
                ++finiteCount;
            } else {
                hasInfNeighbor = true;
            }
        }

        if (finiteCount >= 1 && hasInfNeighbor) {
            maxGain = std::max(maxGain, 100);
        } else if (finiteCount >= 2 && maxD > minD + 2) {
            maxGain = std::max(maxGain, static_cast<int>(maxD - minD - 2));
        }
    }
    return maxGain;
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