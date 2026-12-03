#include "planning/ReservationTable.hpp"

namespace mapf {

void ReservationTable::reservePath(const Path& path) { (void)path; /* TODO */ }
bool ReservationTable::isVertexFree(Cell c, Time t) const { (void)c; (void)t; return true; /* TODO */ }
bool ReservationTable::isEdgeFree(Cell from, Cell to, Time t) const { (void)from; (void)to; (void)t; return true; /* TODO */ }
void ReservationTable::clear() { /* TODO */ }

}  // namespace mapf
