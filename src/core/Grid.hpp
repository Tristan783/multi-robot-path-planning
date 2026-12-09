#pragma once
#include <cstddef>
#include <cstdint>
#include <vector>
#include "core/Types.hpp"

namespace mapf {

struct WallChange {
    Cell cell;
    bool blocked;   // nouvel état de la case
};

class Grid {
public:
    Grid(int width, int height);

    int width() const  { return width_; }
    int height() const { return height_; }
    int cellCount() const { return width_ * height_; }

    bool inBounds(Cell c) const;
    bool isBlocked(Cell c) const;      
    bool setBlocked(Cell c, bool blocked);
    void clear();
    void resize(int width, int height);

    bool isBlockedIndex(int i) const { return blocked_[i] != 0; }
    int  indexOf(Cell c) const { return c.y * width_ + c.x; }

    std::vector<Cell> neighbors(Cell c) const;

    template <typename F>
    void forEachNeighbor(Cell c, F&& fn) const {
        if (!inBounds(c)) return;
        const int idx = indexOf(c);
        if (c.x > 0 && !blocked_[idx - 1])            fn(Cell{c.x - 1, c.y});
        if (c.x + 1 < width_ && !blocked_[idx + 1])   fn(Cell{c.x + 1, c.y});
        if (c.y > 0 && !blocked_[idx - width_])       fn(Cell{c.x, c.y - 1});
        if (c.y + 1 < height_ && !blocked_[idx + width_]) fn(Cell{c.x, c.y + 1});
    }

    std::size_t journalEnd() const { return base_ + log_.size(); }
    bool changesSince(std::size_t cursor, std::vector<WallChange>& out) const;
    void trimBefore(std::size_t cursor);

private:
    int width_;
    int height_;
    std::vector<std::uint8_t> blocked_;

    std::vector<WallChange> log_;
    std::size_t base_ = 0;
};

}  // namespace mapf