#include "pkc/heuristics/sides.hpp"

namespace pkc {

bool forward_side(const ConstraintRow& row, const std::vector<double>& point) {
    const double value = point.at(row.mode == ConstraintMode::x ? 0 : 1);
    return row.cmp == Comparison::less_equal ? value <= row.rhs : value >= row.rhs;
}

}  // namespace pkc
