#include "core/Grid.hpp"

namespace mapf {

Grid::Grid(int width, int height)
    : width_(width), height_(height), blocked_(width * height, 0) {}

bool Grid::inBounds(Cell c) const {
    return c.x >= 0 && c.y >= 0 && c.x < width_ && c.y < height_;
}

bool Grid::isBlocked(Cell c) const {
    return !inBounds(c) || blocked_[index(c)] != 0;
}

void Grid::setBlocked(Cell c, bool blocked) {
    if (inBounds(c)) blocked_[index(c)] = blocked ? 1 : 0;
}

void Grid::clear() {
    std::fill(blocked_.begin(), blocked_.end(), 0);
}

std::vector<Cell> Grid::neighbors(Cell c) const {
    if (!inBounds(c)) return {};
    int x = c.x;
    int y = c.y;
    std::vector<Cell> result;
    if (x > 0 && !isBlocked({x - 1, y})) result.push_back({x - 1, y});
    if (x < width_ - 1 && !isBlocked({x + 1, y})) result.push_back({x + 1, y});
    if (y > 0 && !isBlocked({x, y - 1})) result.push_back({x, y - 1});
    if (y < height_ - 1 && !isBlocked({x, y + 1})) result.push_back({x, y + 1});
    return result;
}

}
