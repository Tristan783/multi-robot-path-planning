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
    void reservePath(const Path& path);

    bool isVertexFree(Cell c, Time t) const;
    bool isEdgeFree(Cell from, Cell to, Time t) const;

    void clear();
    Time latestTime() const { return latest_; }

private:
    std::unordered_set<NodeKey, NodeHash> nodes_;
    std::unordered_set<EdgeKey, EdgeHash> edges_;
    std::unordered_map<Cell, Time, CellHash> occupied_;
    Time latest_ = 0;
};

}  // namespace mapf
