#include "planning/GoalAssigner.hpp"
#include <algorithm>
#include <cassert>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <unordered_map>
#include <utility>
#include <vector>

namespace mapf {

namespace {

using Cost     = std::pair<int, int>;       // {plus long itinéraire, total}
using IntRoute = std::vector<int>;          // indices dans activeGoals

constexpr int PRUNE_THRESHOLD = 40;
constexpr int K_NEAR          = 24;

struct AssignContext {
    int R = 0;
    int G = 0;
    std::vector<const Goal*> activeGoals;
    std::unordered_map<GoalId, int> goalIndexById;
    std::unordered_map<RobotId, int> robotIndexById;
    std::vector<int> distRG;                // R * G
    std::vector<int> distGG;                // G * G
    std::vector<std::uint8_t> allowed;      // R * G
    bool usePruning = false;
    std::vector<std::uint8_t> nearMask;     // G * G (quand usePruning)

    std::vector<IntRoute> routes;
    std::vector<int> routeLen;
    int totalLen = 0;
    int maxLen = 0;
    int maxCount = 0;

    AssignContext(const World& world, const DistanceCache& cache) {
        const auto& robots = world.robots();
        const auto& goals  = world.goals();
        const Grid& grid   = world.grid();

        R = static_cast<int>(robots.size());
        robotIndexById.reserve(robots.size());
        for (int r = 0; r < R; ++r) {
            robotIndexById[robots[r].id] = r;
        }

        activeGoals.reserve(goals.size());
        for (const Goal& g : goals) {
            if (!g.done) activeGoals.push_back(&g);
        }
        G = static_cast<int>(activeGoals.size());

        goalIndexById.reserve(activeGoals.size());
        for (int g = 0; g < G; ++g) {
            goalIndexById[activeGoals[g]->id] = g;
        }

        distRG.assign(static_cast<std::size_t>(R) * G, DistanceCache::INF);
        distGG.assign(static_cast<std::size_t>(G) * G, DistanceCache::INF);
        allowed.assign(static_cast<std::size_t>(R) * G, 0);

        for (int g = 0; g < G; ++g) {
            const Goal& goal = *activeGoals[g];
            for (int r = 0; r < R; ++r) {
                const int d = cache.distance(goal.id, robots[r].pos, grid);
                distRG[r * G + g] = d;
                if ((goal.owner == ANY_ROBOT || goal.owner == robots[r].id) &&
                    d < DistanceCache::INF) {
                    allowed[r * G + g] = 1;
                }
            }
            for (int g1 = 0; g1 < G; ++g1) {
                distGG[g1 * G + g] = cache.distance(goal.id, activeGoals[g1]->pos, grid);
            }
        }

        if (G > PRUNE_THRESHOLD) {
            usePruning = true;
            nearMask.assign(static_cast<std::size_t>(G) * G, 0);
            std::vector<std::pair<int, int>> neighbors;
            neighbors.reserve(static_cast<std::size_t>(G));
            for (int g1 = 0; g1 < G; ++g1) {
                neighbors.clear();
                for (int g2 = 0; g2 < G; ++g2) {
                    if (g1 == g2) continue;
                    const int d = distGG[g1 * G + g2];
                    if (d < DistanceCache::INF) {
                        neighbors.emplace_back(d, g2);
                    }
                }
                const int take = std::min<int>(K_NEAR, static_cast<int>(neighbors.size()));
                if (take > 0) {
                    std::nth_element(neighbors.begin(),
                                     neighbors.begin() + take,
                                     neighbors.end());
                    for (int k = 0; k < take; ++k) {
                        const int g2 = neighbors[k].second;
                        nearMask[g1 * G + g2] = 1;
                        nearMask[g2 * G + g1] = 1;
                    }
                }
            }
        }

        routes.resize(static_cast<std::size_t>(R));
        routeLen.assign(static_cast<std::size_t>(R), 0);
        maxCount = R;
    }

    int dRG(int r, int g) const { return distRG[r * G + g]; }
    int dGG(int g1, int g2) const { return distGG[g1 * G + g2]; }
    bool can(int r, int g) const { return allowed[r * G + g] != 0; }
    bool isNear(int g1, int g2) const {
        return !usePruning || nearMask[g1 * G + g2] != 0;
    }

    int recomputeRouteLen(int r) const {
        const IntRoute& route = routes[r];
        if (route.empty()) return 0;
        int len = dRG(r, route[0]);
        for (std::size_t i = 1; i < route.size(); ++i) {
            len += dGG(route[i - 1], route[i]);
        }
        return len;
    }

    void recomputeMax() {
        maxLen = 0;
        maxCount = 0;
        for (int len : routeLen) {
            if (len > maxLen) {
                maxLen = len;
                maxCount = 1;
            } else if (len == maxLen) {
                ++maxCount;
            }
        }
    }

    void syncAllLengths() {
        totalLen = 0;
        for (int r = 0; r < R; ++r) {
            routeLen[r] = recomputeRouteLen(r);
            totalLen += routeLen[r];
        }
        recomputeMax();
    }

    Cost currentCost() const { return {maxLen, totalLen}; }

    Cost costAfter1(int r, int newLenR) const {
        const int newTotal = totalLen - routeLen[r] + newLenR;
        int newMax = maxLen;
        if (newLenR >= maxLen) {
            newMax = newLenR;
        } else if (routeLen[r] == maxLen && maxCount == 1) {
            newMax = newLenR;
            for (int k = 0; k < R; ++k) {
                if (k != r && routeLen[k] > newMax) newMax = routeLen[k];
            }
        }
        return {newMax, newTotal};
    }

    Cost costAfter2(int r1, int newLen1, int r2, int newLen2) const {
        const int newTotal = totalLen - routeLen[r1] - routeLen[r2] + newLen1 + newLen2;
        const int candMax = std::max(newLen1, newLen2);
        const int droppedMax = (routeLen[r1] == maxLen ? 1 : 0) +
                               (routeLen[r2] == maxLen ? 1 : 0);
        int newMax = maxLen;
        if (candMax >= maxLen) {
            newMax = candMax;
        } else if (droppedMax >= maxCount) {
            newMax = candMax;
            for (int k = 0; k < R; ++k) {
                if (k != r1 && k != r2 && routeLen[k] > newMax) newMax = routeLen[k];
            }
        }
        return {newMax, newTotal};
    }

    int deltaInsert(int r, int pos, int g) const {
        const IntRoute& route = routes[r];
        const int k = static_cast<int>(route.size());
        if (k == 0) return dRG(r, g);
        if (pos == 0) return dRG(r, g) + dGG(g, route[0]) - dRG(r, route[0]);
        if (pos == k) return dGG(route[k - 1], g);
        return dGG(route[pos - 1], g) + dGG(g, route[pos]) - dGG(route[pos - 1], route[pos]);
    }

    int deltaRemove(int r, int i) const {
        const IntRoute& route = routes[r];
        const int k = static_cast<int>(route.size());
        if (k == 1) return -dRG(r, route[0]);
        if (i == 0) return dRG(r, route[1]) - dRG(r, route[0]) - dGG(route[0], route[1]);
        if (i == k - 1) return -dGG(route[k - 2], route[k - 1]);
        return dGG(route[i - 1], route[i + 1]) - dGG(route[i - 1], route[i]) - dGG(route[i], route[i + 1]);
    }

    int deltaRelocateSameRoute(int r, int i, int j, int dRemoveI) const {
        const IntRoute& route = routes[r];
        const int k = static_cast<int>(route.size());
        const int g = route[i];
        auto atRem = [&](int idx) -> int {
            return route[idx < i ? idx : idx + 1];
        };
        int dIns = 0;
        if (j == 0) {
            dIns = dRG(r, g) + dGG(g, atRem(0)) - dRG(r, atRem(0));
        } else if (j == k - 1) {
            dIns = dGG(atRem(k - 2), g);
        } else {
            dIns = dGG(atRem(j - 1), g) + dGG(g, atRem(j)) - dGG(atRem(j - 1), atRem(j));
        }
        return dRemoveI + dIns;
    }

    int deltaReplace(int r, int idx, int newG) const {
        const IntRoute& route = routes[r];
        const int k = static_cast<int>(route.size());
        const int oldG = route[idx];
        int delta = (idx == 0)
            ? (dRG(r, newG) - dRG(r, oldG))
            : (dGG(route[idx - 1], newG) - dGG(route[idx - 1], oldG));
        if (idx + 1 < k) {
            delta += dGG(newG, route[idx + 1]) - dGG(oldG, route[idx + 1]);
        }
        return delta;
    }

    int deltaSwapSameRoute(int r, int i, int j) const {
        const IntRoute& route = routes[r];
        const int k = static_cast<int>(route.size());
        if (j > i + 1) {
            return deltaReplace(r, i, route[j]) + deltaReplace(r, j, route[i]);
        }
        int delta = (i == 0)
            ? (dRG(r, route[j]) - dRG(r, route[i]))
            : (dGG(route[i - 1], route[j]) - dGG(route[i - 1], route[i]));
        delta += dGG(route[j], route[i]) - dGG(route[i], route[j]);
        if (j + 1 < k) {
            delta += dGG(route[i], route[j + 1]) - dGG(route[j], route[j + 1]);
        }
        return delta;
    }

    int deltaTwoOpt(int r, int i, int j) const {
        const IntRoute& route = routes[r];
        const int k = static_cast<int>(route.size());
        int delta = (i == 0)
            ? (dRG(r, route[j - 1]) - dRG(r, route[i]))
            : (dGG(route[i - 1], route[j - 1]) - dGG(route[i - 1], route[i]));
        if (j < k) {
            delta += dGG(route[i], route[j]) - dGG(route[j - 1], route[j]);
        }
        return delta;
    }

    void applyRouteLenChange(int r, int newLenR) {
        totalLen += (newLenR - routeLen[r]);
        routeLen[r] = newLenR;
        assert(routeLen[r] == recomputeRouteLen(r) && "incremental route length mismatch");
    }
};

// Étape 1 (Option C, O(G^2)) : on maintient le meilleur slot d'insertion pour
// chaque paire (g, r), et on ne met à jour que la colonne du robot choisi.
void insertPending(AssignContext& ctx, std::vector<int> pending) {
    if (pending.empty()) return;

    std::vector<int> bestDelta(static_cast<std::size_t>(ctx.G) * ctx.R, 0);
    std::vector<int> bestPos(static_cast<std::size_t>(ctx.G) * ctx.R, 0);

    auto scanCell = [&](int g, int r) {
        const int k = static_cast<int>(ctx.routes[r].size());
        int bPos = 0;
        int bDelta = ctx.deltaInsert(r, 0, g);
        for (int pos = 1; pos <= k; ++pos) {
            const int d = ctx.deltaInsert(r, pos, g);
            if (d < bDelta) {
                bDelta = d;
                bPos = pos;
            }
        }
        bestDelta[g * ctx.R + r] = bDelta;
        bestPos[g * ctx.R + r] = bPos;
    };

    for (int g : pending) {
        for (int r = 0; r < ctx.R; ++r) {
            if (ctx.can(r, g)) scanCell(g, r);
        }
    }

    while (!pending.empty()) {
        bool hasChoice = false;
        Cost chosenCost{-1, -1};
        std::size_t chosenPendingIdx = 0;
        int chosenR = -1;
        int chosenPos = 0;
        int chosenNewLenR = 0;

        for (std::size_t p = 0; p < pending.size();) {
            const int g = pending[p];
            bool hasBest = false;
            Cost bestCost{};
            int bestR = -1;
            int bPos = 0;
            int bestNewLenR = 0;

            for (int r = 0; r < ctx.R; ++r) {
                if (!ctx.can(r, g)) continue;
                const int newLenR = ctx.routeLen[r] + bestDelta[g * ctx.R + r];
                const Cost c = ctx.costAfter1(r, newLenR);
                if (!hasBest || c < bestCost) {
                    hasBest = true;
                    bestCost = c;
                    bestR = r;
                    bPos = bestPos[g * ctx.R + r];
                    bestNewLenR = newLenR;
                }
            }

            if (!hasBest) {  // inatteignable : on l'oublie
                pending[p] = pending.back();
                pending.pop_back();
                continue;
            }
            if (!hasChoice || bestCost > chosenCost) {
                hasChoice = true;
                chosenCost = bestCost;
                chosenPendingIdx = p;
                chosenR = bestR;
                chosenPos = bPos;
                chosenNewLenR = bestNewLenR;
            }
            ++p;
        }

        if (!hasChoice) break;

        const int chosenG = pending[chosenPendingIdx];
        ctx.routes[chosenR].insert(ctx.routes[chosenR].begin() + chosenPos, chosenG);
        ctx.applyRouteLenChange(chosenR, chosenNewLenR);
        ctx.recomputeMax();

        pending[chosenPendingIdx] = pending.back();
        pending.pop_back();

        for (int g : pending) {
            if (!ctx.can(chosenR, g)) continue;
            const int idx = g * ctx.R + chosenR;
            const int oldPos = bestPos[idx];
            if (oldPos == chosenPos) {
                scanCell(g, chosenR);
            } else {
                const int shifted = (oldPos > chosenPos) ? (oldPos + 1) : oldPos;
                int bPos = shifted;
                int bDelta = bestDelta[idx];
                for (int candPos : {chosenPos, chosenPos + 1}) {
                    const int d = ctx.deltaInsert(chosenR, candPos, g);
                    if (d < bDelta || (d == bDelta && candPos < bPos)) {
                        bDelta = d;
                        bPos = candPos;
                    }
                }
                bestDelta[idx] = bDelta;
                bestPos[idx] = bPos;
            }
        }
    }
}

// Étape 2 : recherche locale sans copie. On garde toute modification qui améliore le coût.
// Quand G > PRUNE_THRESHOLD, les mouvements sont élagués aux K_NEAR voisins les plus proches.
bool improveOnce(AssignContext& ctx,
                 bool prioritizeBottleneck,
                 bool hasDeadline,
                 std::chrono::steady_clock::time_point deadline) {
    const Cost current = ctx.currentCost();

    std::vector<int> robotOrder;
    robotOrder.reserve(static_cast<std::size_t>(ctx.R));
    if (prioritizeBottleneck) {
        for (int r = 0; r < ctx.R; ++r) {
            if (ctx.routeLen[r] == ctx.maxLen) robotOrder.push_back(r);
        }
        for (int r = 0; r < ctx.R; ++r) {
            if (ctx.routeLen[r] != ctx.maxLen) robotOrder.push_back(r);
        }
    } else {
        for (int r = 0; r < ctx.R; ++r) robotOrder.push_back(r);
    }

    for (int a : robotOrder) {
        const int ka = static_cast<int>(ctx.routes[a].size());
        for (int i = 0; i < ka; ++i) {
            if (hasDeadline && std::chrono::steady_clock::now() >= deadline) {
                return false;
            }

            const int g = ctx.routes[a][i];
            const int dRemA = ctx.deltaRemove(a, i);
            const int lenAWithoutI = ctx.routeLen[a] + dRemA;
            auto atRemA = [&](int idx) -> int {
                return ctx.routes[a][idx < i ? idx : idx + 1];
            };

            for (int b : robotOrder) {
                if (!ctx.can(b, g)) continue;

                // a) déplacer (a, i) -> (b, j)
                if (b == a) {
                    for (int j = 0; j < ka; ++j) {
                        if (j == i) continue;
                        if (ctx.usePruning && std::abs(j - i) > 4 && j > 0 && j < ka - 1 &&
                            !ctx.isNear(g, atRemA(j - 1)) && !ctx.isNear(g, atRemA(j))) {
                            continue;
                        }
                        const int newLenA = ctx.routeLen[a] + ctx.deltaRelocateSameRoute(a, i, j, dRemA);
                        if (ctx.costAfter1(a, newLenA) < current) {
                            ctx.routes[a].erase(ctx.routes[a].begin() + i);
                            ctx.routes[a].insert(ctx.routes[a].begin() + j, g);
                            ctx.applyRouteLenChange(a, newLenA);
                            ctx.recomputeMax();
                            return true;
                        }
                    }
                } else {
                    const int kb = static_cast<int>(ctx.routes[b].size());
                    for (int j = 0; j <= kb; ++j) {
                        if (ctx.usePruning && j > 0 && j < kb &&
                            !ctx.isNear(g, ctx.routes[b][j - 1]) &&
                            !ctx.isNear(g, ctx.routes[b][j])) {
                            continue;
                        }
                        const int newLenB = ctx.routeLen[b] + ctx.deltaInsert(b, j, g);
                        if (ctx.costAfter2(a, lenAWithoutI, b, newLenB) < current) {
                            ctx.routes[a].erase(ctx.routes[a].begin() + i);
                            ctx.routes[b].insert(ctx.routes[b].begin() + j, g);
                            ctx.applyRouteLenChange(a, lenAWithoutI);
                            ctx.applyRouteLenChange(b, newLenB);
                            ctx.recomputeMax();
                            return true;
                        }
                    }
                }

                // b) échanger (a, i) <-> (b, j)
                const int kb = static_cast<int>(ctx.routes[b].size());
                const int jStart = (b == a) ? (i + 1) : 0;
                for (int j = jStart; j < kb; ++j) {
                    const int gB = ctx.routes[b][j];
                    if (!ctx.can(a, gB)) continue;
                    if (ctx.usePruning) {
                        const bool closeEnough =
                            ctx.isNear(g, gB) ||
                            (b == a && j - i <= 8) ||
                            (b != a &&
                             ((j > 0 && ctx.isNear(g, ctx.routes[b][j - 1])) ||
                              (j + 1 < kb && ctx.isNear(g, ctx.routes[b][j + 1]))));
                        if (!closeEnough) continue;
                    }

                    if (b == a) {
                        const int newLenA = ctx.routeLen[a] + ctx.deltaSwapSameRoute(a, i, j);
                        if (ctx.costAfter1(a, newLenA) < current) {
                            std::swap(ctx.routes[a][i], ctx.routes[a][j]);
                            ctx.applyRouteLenChange(a, newLenA);
                            ctx.recomputeMax();
                            return true;
                        }
                    } else {
                        const int newLenA = ctx.routeLen[a] + ctx.deltaReplace(a, i, gB);
                        const int newLenB = ctx.routeLen[b] + ctx.deltaReplace(b, j, g);
                        if (ctx.costAfter2(a, newLenA, b, newLenB) < current) {
                            std::swap(ctx.routes[a][i], ctx.routes[b][j]);
                            ctx.applyRouteLenChange(a, newLenA);
                            ctx.applyRouteLenChange(b, newLenB);
                            ctx.recomputeMax();
                            return true;
                        }
                    }
                }
            }

            // c) 2-opt sur routes[a][i .. j-1]
            for (int j = i + 2; j <= ka; ++j) {
                if (ctx.usePruning && (j - i > 16)) {
                    const bool endNear =
                        (i > 0 && ctx.isNear(ctx.routes[a][i - 1], ctx.routes[a][j - 1])) ||
                        (j < ka && ctx.isNear(g, ctx.routes[a][j]));
                    if (!endNear) continue;
                }
                const int newLenA = ctx.routeLen[a] + ctx.deltaTwoOpt(a, i, j);
                if (ctx.costAfter1(a, newLenA) < current) {
                    std::reverse(ctx.routes[a].begin() + i, ctx.routes[a].begin() + j);
                    ctx.applyRouteLenChange(a, newLenA);
                    ctx.recomputeMax();
                    return true;
                }
            }
        }
    }
    return false;
}

}  // namespace

std::vector<Itinerary> GreedyAssigner::assign(const World& world,
                                              const DistanceCache& cache,
                                              const AssignOptions& options) {
    if (world.robots().empty()) return {};

    AssignContext ctx(world, cache);
    std::vector<int> pending;

    if (options.warmStart != nullptr && ctx.G > 0) {
        std::vector<std::uint8_t> placed(static_cast<std::size_t>(ctx.G), 0);
        for (const Itinerary& prev : *options.warmStart) {
            const auto rIt = ctx.robotIndexById.find(prev.robot);
            if (rIt == ctx.robotIndexById.end()) continue;
            const int r = rIt->second;

            for (GoalId gid : prev.goals) {
                const auto gIt = ctx.goalIndexById.find(gid);
                if (gIt == ctx.goalIndexById.end()) continue;
                const int gIdx = gIt->second;
                if (placed[gIdx] || !ctx.can(r, gIdx)) continue;

                ctx.routes[r].push_back(gIdx);
                placed[gIdx] = 1;
            }
        }
        ctx.syncAllLengths();

        pending.reserve(static_cast<std::size_t>(ctx.G));
        for (int g = 0; g < ctx.G; ++g) {
            if (!placed[g]) pending.push_back(g);
        }
    } else {
        pending.resize(static_cast<std::size_t>(ctx.G));
        for (int g = 0; g < ctx.G; ++g) pending[g] = g;
    }

    const bool hasDeadline = options.timeBudgetMs > 0.0;
    const auto deadline = hasDeadline
        ? std::chrono::steady_clock::now() +
          std::chrono::duration_cast<std::chrono::steady_clock::duration>(
              std::chrono::duration<double, std::milli>(options.timeBudgetMs))
        : std::chrono::steady_clock::time_point{};

    insertPending(ctx, std::move(pending));
    while (improveOnce(ctx, options.prioritizeBottleneck, hasDeadline, deadline)) {}

    std::vector<Itinerary> result;
    result.reserve(static_cast<std::size_t>(ctx.R));
    for (int r = 0; r < ctx.R; ++r) {
        Itinerary it;
        it.robot = world.robots()[r].id;
        it.goals.reserve(ctx.routes[r].size());
        for (int gIdx : ctx.routes[r]) {
            it.goals.push_back(ctx.activeGoals[gIdx]->id);
        }
        it.estimatedLength = ctx.routeLen[r];
        result.push_back(std::move(it));
    }
    return result;
}

}  // namespace mapf
