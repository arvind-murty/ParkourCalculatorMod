#include "support/spatial.hpp"

#include <algorithm>
#include <cstdint>
#include <cstdio>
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
        scene.blocks.push_back({id, static_cast<std::int64_t>(i), {box[0], box[3], box[2], box[5]}, box[4]});
    }
    scene.geometry = build_scene_geometry(scene);
    return scene;
}

std::vector<NumBox> boxes_of(const Value& rows) {
    std::vector<NumBox> out;
    for (const Value& row : items(rows)) out.push_back(box_of(row));
    return out;
}

NumBox box_of(const Value& row) {
    NumBox out{};
    for (std::size_t a = 0; a < 6; ++a) out[a] = num(items(row).at(a));
    return out;
}

Value value_of(const NumBox& box) {
    Array out;
    for (double v : box) out.push_back(value(v));
    return array(out);
}

bool contains_point(const NumBox& box, const std::array<double, 3>& point) {
    for (int a = 0; a < 3; ++a)
        if (!(box[a] <= point[a] && point[a] <= box[a + 3])) return false;
    return true;
}

std::vector<const Face*> faces_of(const SceneGeometry& geometry, std::int64_t solid, int axis, std::int64_t sign) {
    std::vector<const Face*> out;
    for (const Face& f : geometry.faces(axis, sign))
        if (std::binary_search(f.members.begin(), f.members.end(), solid)) out.push_back(&f);
    return out;
}

SceneGeometry named(const Value& solids) {
    std::vector<std::string> ids;
    for (std::size_t i = 0; i < items(solids).size(); ++i) ids.push_back("b" + std::to_string(i));
    return SceneGeometry(boxes_of(solids), ids);
}

std::string bound_text(const SideBound& b) {
    char text[32];
    std::snprintf(text, sizeof text, "%c %s %.4f", "XYZ"[static_cast<int>(b.axis)], b.direction > 0 ? ">=" : "<=",
                  b.plane);
    return text;
}

std::vector<std::string> way_text(const FaceSide& way) {
    std::vector<std::string> bounds;
    for (const SideBound& b : way.bounds) bounds.push_back(bound_text(b));
    std::sort(bounds.begin(), bounds.end());
    return bounds;
}

}  // namespace pkc::test
