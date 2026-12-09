#include "core/Grid.hpp"
#include <algorithm>

namespace mapf {

Grid::Grid(int width, int height)
    : width_(width), height_(height),
      blocked_(static_cast<std::size_t>(width) * height, 0) {}

bool Grid::inBounds(Cell c) const {
    return c.x >= 0 && c.y >= 0 && c.x < width_ && c.y < height_;
}

bool Grid::isBlocked(Cell c) const {
    return !inBounds(c) || blocked_[indexOf(c)] != 0;
}

bool Grid::setBlocked(Cell c, bool blocked) {
    if (!inBounds(c)) return false;
    const std::uint8_t v = blocked ? 1 : 0;
    std::uint8_t& slot = blocked_[indexOf(c)];
    if (slot == v) return false;
    slot = v;
    log_.push_back({c, blocked});
    return true;
}

void Grid::clear() {
    for (int i = 0; i < cellCount(); ++i) {
        if (blocked_[i]) {
            blocked_[i] = 0;
            log_.push_back({Cell{i % width_, i / width_}, false});
        }
    }
}

void Grid::resize(int width, int height) {
    width_ = std::max(1, width);
    height_ = std::max(1, height);
    blocked_.assign(static_cast<std::size_t>(width_) * height_, 0);
    log_.clear();
    ++base_;
}

std::vector<Cell> Grid::neighbors(Cell c) const {
    std::vector<Cell> result;
    if (!inBounds(c)) return result;
    result.reserve(4);
    const Cell candidates[4] = {
        {c.x - 1, c.y}, {c.x + 1, c.y}, {c.x, c.y - 1}, {c.x, c.y + 1}};
    for (const Cell& n : candidates)
        if (!isBlocked(n)) result.push_back(n);
    return result;
}

bool Grid::changesSince(std::size_t cursor, std::vector<WallChange>& out) const {
    out.clear();
    if (cursor < base_ || cursor > journalEnd()) return false;
    out.assign(log_.begin() + static_cast<std::ptrdiff_t>(cursor - base_), log_.end());
    return true;
}

void Grid::trimBefore(std::size_t cursor) {
    if (cursor <= base_) return;
    const std::size_t n = std::min(cursor - base_, log_.size());
    log_.erase(log_.begin(), log_.begin() + static_cast<std::ptrdiff_t>(n));
    base_ += n;
}

}  // namespace mapf
