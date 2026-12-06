#include "support/values.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <iterator>
#include <optional>
#include <regex>
#include <sstream>
#include <stdexcept>
#include <utility>

#include "pkc/canonical.hpp"
#include "pkc/io/store.hpp"
#include "pkc/movement/contact_combinations.hpp"
#include "pkc/scene/route.hpp"
#include "pkc/spatial/surfaces.hpp"
#include "codec.hpp"
#include "schema.hpp"

namespace pkc::test {
namespace {

std::optional<std::string> difference(const Value& expected, const Value& actual, const std::string& path) {
    double x, y;
    const bool numbers = numeric(expected, x) && numeric(actual, y);
    if (!numbers && is_list(expected) && is_list(actual)) {
        const Array &left = items(expected), &right = items(actual);
        for (std::size_t i = 0; i < std::min(left.size(), right.size()); ++i)
            if (auto found = difference(left[i], right[i], path + "[" + std::to_string(i) + "]")) return found;
        if (left.size() != right.size())
            return path + ": length " + std::to_string(left.size()) + " != " + std::to_string(right.size());
        return std::nullopt;
    }
    if (!numbers && is_object(expected) && is_object(actual)) {
        const Object &left = fields(expected), &right = fields(actual);
        for (const auto& [name, value] : left) {
            const Value* other = get(right, name);
            if (!other) return path + "." + name + ": missing from actual";
            if (auto found = difference(value, *other, path + "." + name)) return found;
        }
        for (const auto& [name, value] : right)
            if (!get(left, name)) return path + "." + name + ": not expected";
        return std::nullopt;
    }
    if (json_equal(expected, actual)) return std::nullopt;
    return path + ": " + dumps(expected, true, true) + " != " + dumps(actual, true, true);
}

std::optional<std::string> mismatch(const Value& expected, const Value& actual, const std::string& path) {
    if (expected.data.index() != actual.data.index())
        return path + ": " + dumps(expected, true, true) + " != " + dumps(actual, true, true) + " (types differ)";
    if (const auto* x = std::get_if<double>(&expected.data)) {
        const double y = std::get<double>(actual.data);
        if (std::isnan(*x) && std::isnan(y)) return std::nullopt;
        if (std::isinf(*x) || std::isinf(y)) return *x == y ? std::nullopt : std::optional<std::string>(path + ": infinities differ");
        if (float_text(*x) == float_text(y)) return std::nullopt;
        return path + ": " + float_text(*x) + " != " + float_text(y);
    }
    if (is_list(expected)) {
        const Array &left = items(expected), &right = items(actual);
        for (std::size_t i = 0; i < std::min(left.size(), right.size()); ++i)
            if (auto found = mismatch(left[i], right[i], path + "[" + std::to_string(i) + "]")) return found;
        if (left.size() != right.size())
            return path + ": length " + std::to_string(left.size()) + " != " + std::to_string(right.size());
        return std::nullopt;
    }
    if (is_object(expected)) {
        const Object &left = fields(expected), &right = fields(actual);
        for (const auto& [name, value] : left) {
            const Value* other = get(right, name);
            if (!other) return path + "." + name + ": missing from actual";
            if (auto found = mismatch(value, *other, path + "." + name)) return found;
        }
        for (const auto& [name, value] : right)
            if (!get(left, name)) return path + "." + name + ": not expected";
        return std::nullopt;
    }
    if (json_equal(expected, actual)) return std::nullopt;
    return path + ": " + dumps(expected, true, true) + " != " + dumps(actual, true, true);
}

Value decoded(const Value& value) {
    if (is_list(value)) {
        Array out;
        for (const Value& v : items(value)) out.push_back(decoded(v));
        return array(std::move(out));
    }
    if (!is_object(value)) return value;
    const Object& f = fields(value);
    if (f.size() == 1 && f[0].first == "$float") {
        const std::string& tag = as_text(f[0].second);
        return real(tag == "nan" ? std::nan("") : tag == "inf" ? INFINITY : -INFINITY);
    }
    Object out;
    for (const auto& [name, v] : f) out.emplace_back(name, decoded(v));
    return object(std::move(out));
}

}  // namespace

Value json(std::string_view text) { return loads(text); }

Value fixture(const std::string& relative_path) { return read_json(std::string(PKC_TEST_FIXTURES) + "/" + relative_path); }

testing::AssertionResult json_eq(const Value& expected, const Value& actual) {
    if (auto found = difference(expected, actual, "$")) return testing::AssertionFailure() << *found;
    return testing::AssertionSuccess();
}

const Value& key(const Value& object, std::string_view name) { return at(fields(object), name); }

Value timeless(const Value& value) {
    if (is_list(value)) {
        Array out;
        for (const Value& v : items(value)) out.push_back(timeless(v));
        return array(std::move(out));
    }
    if (!is_object(value)) return value;
    Object out;
    for (const auto& [name, v] : fields(value))
        if (name.find("econds") == std::string::npos && name != "timings") out.emplace_back(name, timeless(v));
    return object(std::move(out));
}

Value expected(const std::string& name) {
    return decoded(read_json(std::string(PKC_TEST_FIXTURES) + "/expected/" + name + ".json.gz"));
}

testing::AssertionResult identical(const Value& expected, const Value& actual) {
    if (auto found = mismatch(expected, actual, "$")) return testing::AssertionFailure() << *found;
    return testing::AssertionSuccess();
}

std::uint64_t SplitMix::next() {
    std::uint64_t z = (state_ += 0x9E3779B97F4A7C15ULL);
    z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
    z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
    return z ^ (z >> 31);
}

Value boxes_request(const Value& initial, const Value& velocity, std::int64_t yaw, const Named& blocks) {
    Array list;
    for (const auto& [id, box] : blocks) list.push_back(object({{"id", text(id)}, {"boxes", array({box})}}));
    Object request = fields(json(R"({"version": 1, "sceneModel": "collision_boxes",
        "geometryBounds": [-10, -6, -10, 20, 12, 10], "startBlock": "start", "goalBlock": "goal",
        "maxWallHits": 0, "maxContactCombinations": 0, "movementSearch": {"types": ["normal"], "maxInputs": 30}})"));
    put(request, "initial", object({{"position", initial}, {"velocity", velocity}, {"yaw", integer_value(yaw)}}));
    put(request, "blocks", array(list));
    return object(request);
}

namespace {

// The face of `geometry` on (axis, sign) whose members hold every solid of `boxes`.
std::string face_of_boxes(const SceneGeometry& geometry, const Value& scene, const Value& boxes, int axis,
                          std::int64_t sign) {
    const Array& solids = items(at(fields(at(fields(scene), "collisionScene")), "solids"));
    std::vector<std::int64_t> found;
    for (const Value& box : items(boxes))
        for (std::size_t i = 0; i < solids.size(); ++i)
            if (json_equal(solids[i], box)) found.push_back(static_cast<std::int64_t>(i));
    std::sort(found.begin(), found.end());
    std::vector<std::string> names;
    for (const Face& f : geometry.faces(axis, sign))
        if (!found.empty() && std::includes(f.members.begin(), f.members.end(), found.begin(), found.end()))
            names.push_back(f.name);
    if (names.size() != 1) throw std::invalid_argument("archived event boxes are on " + std::to_string(names.size()) + " faces");
    return names.front();
}

Value named_events(const Value& node, const SceneGeometry& geometry, const Value& scene) {
    if (is_list(node)) {
        Array out;
        for (const Value& item : items(node)) out.push_back(named_events(item, geometry, scene));
        return array(out);
    }
    if (!is_object(node)) return node;
    Object o = fields(node);
    for (auto& [name, v] : o) v = named_events(v, geometry, scene);
    if (get(o, "face") || !get(o, "boxes") || items(at(o, "boxes")).empty()) return object(o);
    if (const Value* c = get(o, "case")) {
        const bool grind = as_text(*c) == "grind";
        put(o, "face", text(face_of_boxes(geometry, scene, at(o, "boxes"), 1, grind ? -1 : 1)));
        if (const Value* lower = get(o, "lowerBoxes")) put(o, "lowerFace", text(face_of_boxes(geometry, scene, *lower, 1, 1)));
    } else if (get(o, "axis") && get(o, "direction") && get(o, "offset")) {
        const int axis = static_cast<int>(std::string("XYZ").find(as_text(at(o, "axis"))));
        put(o, "face", text(face_of_boxes(geometry, scene, at(o, "boxes"), axis, -as_int(at(o, "direction")))));
    }
    return object(o);
}

}  // namespace

Value with_event_faces(const Value& node, const Value& scene) {
    return named_events(node, scene_geometry(scene_from_value(scene)), scene);
}

RouteBlock route_block(const Value& block) {
    const Object& b = fields(block);
    const auto region = [&](const char* name) -> std::optional<Region> {
        const Value* v = get(b, name);
        if (!v) return std::nullopt;
        return Region{num(items(*v).at(0)), num(items(*v).at(1)), num(items(*v).at(2)), num(items(*v).at(3))};
    };
    RouteBlock out;
    if (const Value* id = get(b, "id")) out.id = as_text(*id);
    out.bounds = region("bounds");
    out.center_bounds = region("centerBounds");
    if (const Value* top = get(b, "top")) out.top = num(*top);
    out.derived_footprint = region("_derivedFootprint");
    return out;
}

Value current_events(const Value& node) {
    if (is_list(node)) {
        Array out;
        for (const Value& item : items(node)) out.push_back(current_events(item));
        return array(out);
    }
    if (!is_object(node)) return node;
    Object o = fields(node);
    if (get(o, "airtime") && !get(o, "postExitTicks")) {
        const Value airtime = at(o, "airtime");
        erase(o, "airtime");
        put(o, "duration", airtime);
    }
    if (get(o, "box") && ((get(o, "axis") && get(o, "direction") && get(o, "offset")) || get(o, "case"))) {
        const Value box = at(o, "box");
        erase(o, "box");
        put(o, "boxes", array({box}));
        if (!get(o, "case")) {
            const int axis = static_cast<int>(std::string("XYZ").find(as_text(at(o, "axis"))));
            put(o, "regions", array({face_region(items(box), axis, kSolverMargin)}));
        }
    }
    const Value* reason = get(o, "reason");
    if (reason && is_object(get_or_null(o, "block")) && !get(o, "region") &&
        (as_text(*reason) == "earlier_floor" || as_text(*reason) == "unplanned_stair")) {
        const Object& block = fields(at(o, "block"));
        if (get(block, "bounds") || get(block, "centerBounds") || get(block, "_derivedFootprint")) {
            const auto b = center_bounds(route_block(at(o, "block")));
            put(o, "region", array({value(b[0]), value(b[2]), value(b[1]), value(b[3])}));
        }
    }
    if (const Value* rows = get(o, "positionConstraints"); rows && is_list(*rows)) {
        bool landing = false;
        for (const Value& r : items(*rows))
            landing = landing || (is_object(r) && json_equal(get_or_null(fields(r), "name"), text("normal:landing")));
        if (landing) {
            const Value* owner_list = get(o, "constraintOwners");
            Array kept_rows, kept_owners;
            for (std::size_t i = 0; i < items(*rows).size(); ++i) {
                const Value& r = items(*rows)[i];
                if (json_equal(get_or_null(fields(r), "name"), text("normal:landing"))) continue;
                kept_rows.push_back(r);
                kept_owners.push_back(owner_list ? items(*owner_list).at(i) : integer_value(0));
            }
            const bool owned = owner_list != nullptr;
            put(o, "positionConstraints", array(kept_rows));
            if (owned) put(o, "constraintOwners", array(kept_owners));
        }
    }
    for (auto& [name, item] : o) item = current_events(item);
    return object(std::move(o));
}

bool is(const Value& v, const char* expected) { return json_equal(v, text(expected)); }

const std::string kStandalone = std::string(PKC_TEST_FIXTURES) + "/../..";

std::string fixture_path(const std::string& relative) { return std::string(PKC_TEST_FIXTURES) + "/" + relative; }

std::string recorded(const std::string& relative) {
    if (relative.rfind("fixtures/", 0) == 0) return kStandalone + "/tests/fixtures/movement/" + relative.substr(9);
    throw std::invalid_argument("Unrecognized recorded fixture location: " + relative);
}

std::string file_sha256(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + path);
    const std::string bytes((std::istreambuf_iterator<char>(in)), std::istreambuf_iterator<char>());
    return sha256_hex(bytes);
}

Value replaced(const Value& root, const std::vector<std::string>& path, std::size_t depth, const Value& replacement) {
    if (depth == path.size()) return replacement;
    if (is_list(root)) {
        Array out = items(root);
        Value& slot = out.at(std::stoul(path[depth]));
        slot = replaced(slot, path, depth + 1, replacement);
        return array(out);
    }
    Object out = fields(root);
    put(out, path[depth], replaced(at(out, path[depth]), path, depth + 1, replacement));
    return object(out);
}

Value replaced(const Value& root, const std::vector<std::string>& path, const Value& replacement) {
    return replaced(root, path, 0, replacement);
}

Value face_region(const Array& box, int axis, double clearance) {
    return codec::encode(expanded_face(codec::from_value<Box>(array(box), "box"), axis, clearance));
}

Value head(const Value& list, std::size_t n) {
    const Array& all = items(list);
    return array(Array(all.begin(), all.begin() + static_cast<std::ptrdiff_t>(std::min(n, all.size()))));
}

Value every_other(const Value& vector3) {
    const Array& v = items(vector3);
    return array({v.at(0), v.at(2)});
}

const Value& first_where(const Value& list, const std::function<bool(const Value&)>& match) {
    for (const Value& v : items(list))
        if (match(v)) return v;
    throw std::runtime_error("not found");
}

bool any_of(const Value& list) {
    for (const Value& v : items(list))
        if (is_truthy(v)) return true;
    return false;
}

Array flags(const std::vector<bool>& values) {
    Array out;
    for (const bool v : values) out.push_back(boolean(v));
    return out;
}

void expect_invalid(const std::function<void()>& call, const std::string& pattern) {
    try {
        call();
        ADD_FAILURE() << "no std::invalid_argument, expected /" << pattern << "/";
    } catch (const std::invalid_argument& error) {
        EXPECT_TRUE(std::regex_search(error.what(), std::regex(pattern))) << error.what() << " !~ /" << pattern << "/";
    }
}

double number(const Value& v) { return num(v); }

Value with_field(const Value& row, std::string_view name, Value value) { return object(with(fields(row), name, std::move(value))); }

bool almost_equal(double first, double second) { return std::round((first - second) * 1e7) == 0.; }

std::string read_bytes(const std::string& path) {
    std::ifstream in(path, std::ios::binary);
    if (!in) throw std::runtime_error("cannot read " + path);
    std::ostringstream out;
    out << in.rdbuf();
    return out.str();
}

}  // namespace pkc::test
