#include "support/spatial.hpp"

#include <cstdint>
#include <optional>
#include <string>
#include <variant>

#include "schema.hpp"
#include "support/values.hpp"

namespace pkc::test {

Scene scene_for(const Array& solids, const Value& bounds) {
    Scene scene;
    CollisionScene& collision = scene.collision_scene.emplace();
    collision.bounds = box_of(bounds);
    for (std::size_t i = 0; i < solids.size(); ++i) {
        const Box box = box_of(solids[i]);
        collision.solids.push_back(box);
        const std::string id = std::to_string(i);
        scene.blocks.push_back({id, id, static_cast<std::int64_t>(i), {box[0], box[3], box[2], box[5]}, box[4]});
    }
    return scene;
}

Value decomposed(const Scene& scene) { return decompose(scene, 20000, std::nullopt, true); }

std::vector<NumBox> boxes_of(const Value& rows) {
    std::vector<NumBox> out;
    for (const Value& row : items(rows)) out.push_back(box_of(row));
    return out;
}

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

}  // namespace pkc::test
