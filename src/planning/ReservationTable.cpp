#include "planning/ReservationTable.hpp"



namespace mapf {

void ReservationTable::reservePath(const Path& path) {
    int size = path.size();
    if (size == 0) return;
    nodes_.insert({path[0], 0});
    for (int t = 1; t<size; t++) {
        nodes_.insert({path[t], t});
        edges_.insert({path[t-1], path[t], t-1});
    }
    occupied_[path[size-1]] = size-1;
}
bool ReservationTable::isVertexFree(Cell c, Time t) const {
    auto it = occupied_.find(c);
    if (it != occupied_.end() && t >= it->second) {
        return false;
    }
    return !nodes_.contains({c, t});
}

bool ReservationTable::isEdgeFree(Cell from, Cell to, Time t) const {
    return !edges_.contains({from, to, t});
}
void ReservationTable::clear() {
    nodes_.clear();
    edges_.clear();
    occupied_.clear();
}

}  // namespace mapf
