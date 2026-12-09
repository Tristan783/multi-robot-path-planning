#pragma once
#include <cstddef>
#include <cstdint>
#include <unordered_map>
#include <unordered_set>
#include "core/Types.hpp"

namespace mapf {

struct FastU64Hash {
    std::size_t operator()(std::uint64_t x) const noexcept {
        x = (x ^ (x >> 30)) * 0xbf58476d1ce4e5b9ULL;
        x = (x ^ (x >> 27)) * 0x94d049bb133111ebULL;
        x = x ^ (x >> 31);
        return static_cast<std::size_t>(x);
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
    std::size_t operator()(const EdgeKey& e) const noexcept {
        std::uint64_t h = static_cast<std::uint64_t>(static_cast<std::uint16_t>(e.cell1.x));
        h = (h << 16) | static_cast<std::uint16_t>(e.cell1.y);
        h = (h << 16) | static_cast<std::uint16_t>(e.cell2.x);
        h = (h << 16) | static_cast<std::uint16_t>(e.cell2.y);
        h ^= static_cast<std::uint64_t>(static_cast<std::uint32_t>(e.t)) * 0x9e3779b97f4a7c15ULL;
        return FastU64Hash{}(h);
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
    static std::uint64_t packNode(Cell c, Time t) noexcept {
        return (static_cast<std::uint64_t>(static_cast<std::uint32_t>(t)) << 32) |
               (static_cast<std::uint64_t>(static_cast<std::uint16_t>(c.x)) << 16) |
               static_cast<std::uint64_t>(static_cast<std::uint16_t>(c.y));
    }

    std::unordered_set<std::uint64_t, FastU64Hash> nodes_;
    std::unordered_set<EdgeKey, EdgeHash> edges_;
    std::unordered_map<Cell, Time, CellHash> occupied_;
    Time latest_ = 0;
};

}  // namespace mapf
