#include "planning/GoalAssigner.hpp"
#include <algorithm>
#include <utility>

namespace mapf {

namespace {

using Route  = std::vector<const Goal*>;
using Routes = std::vector<Route>;          // routes[i] = robot world.robots()[i]
using Cost   = std::pair<int, int>;         // {plus long itinéraire, total}

int edge(const DistanceCache& cache, const Grid& grid, Cell from, const Goal& to) {
    return cache.distance(to.id, from, grid);
}

int routeLength(const DistanceCache& cache, const Grid& grid,
                const Robot& robot, const Route& route) {
    int length = 0;
    Cell from = robot.pos;
    for (const Goal* g : route) {
        length += edge(cache, grid, from, *g);
        from = g->pos;
    }
    return length;
}

Cost costOf(const DistanceCache& cache, const World& world, const Routes& routes) {
    Cost cost{0, 0};
    for (std::size_t i = 0; i < routes.size(); ++i) {
        const int len = routeLength(cache, world.grid(), world.robots()[i], routes[i]);
        cost.first = std::max(cost.first, len);
        cost.second += len;
    }
    return cost;
}

bool canServe(const DistanceCache& cache, const Grid& grid,
              const Robot& robot, const Goal& goal) {
    if (goal.owner != ANY_ROBOT && goal.owner != robot.id) return false;
    return edge(cache, grid, robot.pos, goal) < DistanceCache::INF;
}

// Étape 1 : à chaque tour, on place l'objectif le plus "difficile" (celui dont
// la meilleure insertion coûte le plus cher), à sa meilleure place.
Routes insertAll(const DistanceCache& cache, const World& world,
                 std::vector<const Goal*> pending) {
    Routes routes(world.robots().size());

    while (!pending.empty()) {
        Cost chosenCost{-1, -1};
        Routes chosenRoutes;

        for (std::size_t p = 0; p < pending.size();) {
            Cost best{};
            Routes bestRoutes;
            for (std::size_t r = 0; r < routes.size(); ++r) {
                if (!canServe(cache, world.grid(), world.robots()[r], *pending[p])) continue;
                for (std::size_t pos = 0; pos <= routes[r].size(); ++pos) {
                    Routes candidate = routes;
                    candidate[r].insert(candidate[r].begin() + pos, pending[p]);
                    const Cost c = costOf(cache, world, candidate);
                    if (bestRoutes.empty() || c < best) {
                        best = c;
                        bestRoutes = std::move(candidate);
                    }
                }
            }
            if (bestRoutes.empty()) {                 // inatteignable : on l'oublie
                pending.erase(pending.begin() + p);
                continue;
            }
            if (best > chosenCost) {
                chosenCost = best;
                chosenRoutes = std::move(bestRoutes);
            }
            ++p;
        }

        if (chosenRoutes.empty()) break;
        routes = std::move(chosenRoutes);
        pending.erase(std::find_if(pending.begin(), pending.end(), [&](const Goal* g) {
            for (const Route& route : routes)
                if (std::find(route.begin(), route.end(), g) != route.end()) return true;
            return false;
        }));
    }
    return routes;
}

// Étape 2 : recherche locale. On garde toute modification qui améliore le coût.
//   a) déplacer un objectif (même robot ou autre robot)
//   b) échanger deux objectifs
//   c) retourner un morceau d'itinéraire (2-opt)
bool improveOnce(const DistanceCache& cache, const World& world, Routes& routes) {
    const Cost current = costOf(cache, world, routes);
    auto allowed = [&](std::size_t r, const Goal* g) {
        return canServe(cache, world.grid(), world.robots()[r], *g);
    };
    auto accept = [&](Routes& candidate) {
        if (!(costOf(cache, world, candidate) < current)) return false;
        routes = std::move(candidate);
        return true;
    };

    for (std::size_t a = 0; a < routes.size(); ++a) {
        for (std::size_t i = 0; i < routes[a].size(); ++i) {
            const Goal* g = routes[a][i];
            for (std::size_t b = 0; b < routes.size(); ++b) {
                if (!allowed(b, g)) continue;

                Routes removed = routes;                          // a) déplacer
                removed[a].erase(removed[a].begin() + i);
                for (std::size_t j = 0; j <= removed[b].size(); ++j) {
                    Routes candidate = removed;
                    candidate[b].insert(candidate[b].begin() + j, g);
                    if (accept(candidate)) return true;
                }
                for (std::size_t j = 0; j < routes[b].size(); ++j) {  // b) échanger
                    if (!allowed(a, routes[b][j])) continue;
                    Routes candidate = routes;
                    std::swap(candidate[a][i], candidate[b][j]);
                    if (accept(candidate)) return true;
                }
            }
            for (std::size_t j = i + 2; j <= routes[a].size(); ++j) {  // c) 2-opt
                Routes candidate = routes;
                std::reverse(candidate[a].begin() + i, candidate[a].begin() + j);
                if (accept(candidate)) return true;
            }
        }
    }
    return false;
}

}  // namespace

std::vector<Itinerary> GreedyAssigner::assign(const World& world,
                                              const DistanceCache& cache) {
    std::vector<const Goal*> pending;
    for (const Goal& goal : world.goals())
        if (!goal.done) pending.push_back(&goal);

    Routes routes = insertAll(cache, world, std::move(pending));
    while (improveOnce(cache, world, routes)) {}

    std::vector<Itinerary> result;
    for (std::size_t r = 0; r < routes.size(); ++r) {
        const Robot& robot = world.robots()[r];
        Itinerary it;
        it.robot = robot.id;
        for (const Goal* g : routes[r]) it.goals.push_back(g->id);
        it.estimatedLength = routeLength(cache, world.grid(), robot, routes[r]);
        result.push_back(std::move(it));
    }
    return result;
}

}  // namespace mapf
