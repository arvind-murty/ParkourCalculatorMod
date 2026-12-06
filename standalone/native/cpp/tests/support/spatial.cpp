#include "support/spatial.hpp"

#include <algorithm>
#include <cstdint>
#include <optional>
#include <string>
#include <variant>

#include "schema.hpp"
#include "support/values.hpp"

namespace pkc::test {

Value scene_for(const Array& solids, const Value& bounds) {
    Array blocks;
    for (std::size_t i = 0; i < solids.size(); ++i)
        blocks.push_back(object({{"id", text(std::to_string(i))}, {"solidIndex", integer_value(static_cast<std::int64_t>(i))}}));
    return object({{"collisionScene", object({{"bounds", bounds}, {"solids", array(solids)}})}, {"blocks", array(blocks)}});
}

Value decomposed(const Value& scene) { return decompose(scene, 20000, std::nullopt, true); }

NumBox box_of(const Value& row) {
    NumBox out;
    for (std::size_t a = 0; a < 6; ++a) out[a] = num(items(row).at(a));
    return out;
}

Value value_of(const NumBox& box) {
    Array out;
    for (const Num& v : box) out.push_back(value(v));
    return array(out);
}

bool contains_point(const NumBox& box, const std::array<double, 3>& point) {
    for (int a = 0; a < 3; ++a)
        if (!(box[a].value <= point[a] && point[a] <= box[a + 3].value)) return false;
    return true;
}

std::vector<Cell> cells(const Value& d) {
    std::vector<Cell> out;
    for (const Value& row : items(key(d, "cells")))
        out.push_back({box_of(items(row).at(0)), static_cast<int>(std::get<std::int64_t>(items(row).at(1).data))});
    return out;
}

std::vector<std::size_t> locate(const Value& d, const std::array<double, 3>& point) {
    std::vector<std::size_t> out;
    const std::vector<Cell> all = cells(d);
    for (std::size_t i = 0; i < all.size(); ++i)
        if (contains_point(all[i].bounds, point)) out.push_back(i);
    return out;
}

std::vector<const Face*> faces_of(const SceneGeometry& geometry, std::int64_t solid, int axis, std::int64_t sign) {
    std::vector<const Face*> out;
    for (const Face& f : geometry.faces(axis, sign))
        if (std::binary_search(f.members.begin(), f.members.end(), solid)) out.push_back(&f);
    return out;
}

}  // namespace pkc::test
