// Box helpers.
#include "pkc/spatial/cells.hpp"

namespace pkc {

std::vector<NumBox> subtract_open(const NumBox& box, const NumBox& obstacle, bool boundaries) {
    for (int a = 0; a < 3; ++a)
        if (box[a] == box[a + 3] &&
            !(obstacle[a] < box[a] && box[a] < obstacle[a + 3]))
            return {box};
    for (int a = 0; a < 3; ++a)
        if (box[a] < box[a + 3] &&
            (box[a + 3] <= obstacle[a] || box[a] >= obstacle[a + 3]))
            return {box};
    NumBox middle = box;
    std::vector<NumBox> pieces;
    for (int axis = 0; axis < 3; ++axis) {
        if (middle[axis] == middle[axis + 3]) continue;
        const double lo = obstacle[axis] > middle[axis] ? obstacle[axis] : middle[axis];
        const double hi = obstacle[axis + 3] < middle[axis + 3] ? obstacle[axis + 3] : middle[axis + 3];
        if (middle[axis] < lo ||
            (boundaries && middle[axis] == lo && lo == obstacle[axis])) {
            NumBox piece = middle;
            piece[axis + 3] = lo;
            pieces.push_back(piece);
        }
        if (hi < middle[axis + 3] ||
            (boundaries && hi == middle[axis + 3] && middle[axis + 3] == obstacle[axis + 3])) {
            NumBox piece = middle;
            piece[axis] = hi;
            pieces.push_back(piece);
        }
        middle[axis] = lo;
        middle[axis + 3] = hi;
    }
    return pieces;
}

}  // namespace pkc
