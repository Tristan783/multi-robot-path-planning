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
    void setBlocked(Cell c, bool blocked);
    void clear();

    bool isBlockedIndex(int i) const { return blocked_[i] != 0; }
    int  indexOf(Cell c) const { return c.y * width_ + c.x; }

    std::vector<Cell> neighbors(Cell c) const;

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