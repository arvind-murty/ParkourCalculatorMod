// Helpers on JSON values: lookups, copies with a key set, value equality and ordering, numbers that keep their
// integer or real kind, and truthiness.
#pragma once

#include <algorithm>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc {

[[noreturn]] inline void fail(const std::string& message) { throw std::invalid_argument(message); }

inline Value object(Object fields) { return {std::make_shared<const Object>(std::move(fields))}; }
inline Value array(Array items) { return {std::make_shared<const Array>(std::move(items))}; }
inline Value booleans(const std::vector<bool>& values) {
    Array out;
    out.reserve(values.size());
    for (bool v : values) out.push_back({v});
    return array(std::move(out));
}
inline Value text(std::string value) { return {std::move(value)}; }
inline Value integer_value(std::int64_t value) { return {value}; }
inline Value real(double value) { return {value}; }
inline Value boolean(bool value) { return {value}; }
inline const Value kNull{nullptr};

inline const Object& fields(const Value& value) {
    auto* held = std::get_if<std::shared_ptr<const Object>>(&value.data);
    if (!held) fail("expected an object");
    return **held;
}

inline const Array& items(const Value& value) {
    auto* held = std::get_if<std::shared_ptr<const Array>>(&value.data);
    if (!held) fail("expected a list");
    return **held;
}

inline bool is_list(const Value& value) { return std::holds_alternative<std::shared_ptr<const Array>>(value.data); }
inline bool is_object(const Value& value) { return std::holds_alternative<std::shared_ptr<const Object>>(value.data); }
inline bool is_null(const Value& value) { return std::holds_alternative<std::nullptr_t>(value.data); }

inline const Value* get(const Object& object, std::string_view key) {
    for (const auto& [name, value] : object)
        if (name == key) return &value;
    return nullptr;
}

// The value at `key`, or null when absent.
inline const Value& get_or_null(const Object& object, std::string_view key) {
    const Value* value = get(object, key);
    return value ? *value : kNull;
}

inline const Value& at(const Object& object, std::string_view key) {
    if (const Value* value = get(object, key)) return *value;
    fail("Missing key '" + std::string(key) + "'");
}

inline void put(Object& object, std::string_view key, Value value) {
    for (auto& [name, held] : object) {
        if (name == key) {
            held = std::move(value);
            return;
        }
    }
    object.emplace_back(std::string(key), std::move(value));
}

inline const Value& get_or_insert(Object& object, std::string_view key, Value value) {
    if (!get(object, key)) object.emplace_back(std::string(key), std::move(value));
    return at(object, key);
}

inline void erase(Object& object, std::string_view key) {
    object.erase(std::remove_if(object.begin(), object.end(), [&](const auto& field) { return field.first == key; }),
                 object.end());
}

inline Object with(Object object, std::string_view key, Value value) {  // a copy with `key` set
    put(object, key, std::move(value));
    return object;
}

inline const std::string& as_text(const Value& value) {
    auto* held = std::get_if<std::string>(&value.data);
    if (!held) fail("expected a string");
    return *held;
}

inline bool numeric(const Value& value, double& out) {
    if (auto* integer = std::get_if<std::int64_t>(&value.data)) {
        out = static_cast<double>(*integer);
    } else if (auto* real_value = std::get_if<double>(&value.data)) {
        out = *real_value;
    } else if (auto* flag = std::get_if<bool>(&value.data)) {
        out = *flag;
    } else {
        return false;
    }
    return true;
}

// Value equality: numbers compare by value (1 == 1.0 == true), containers elementwise.
inline bool json_equal(const Array& left, const Array& right);

inline bool json_equal(const Value& a, const Value& b) {
    double x, y;
    if (numeric(a, x) && numeric(b, y)) return x == y;
    if (a.data.index() != b.data.index()) return false;
    if (is_null(a)) return true;
    if (auto* s = std::get_if<std::string>(&a.data)) return *s == std::get<std::string>(b.data);
    if (is_list(a)) return json_equal(items(a), items(b));
    const auto &left = fields(a), &right = fields(b);
    if (left.size() != right.size()) return false;
    for (const auto& [key, value] : left) {
        const Value* other = get(right, key);
        if (!other || !json_equal(value, *other)) return false;
    }
    return true;
}

inline bool json_equal(const Array& left, const Array& right) {
    if (left.size() != right.size()) return false;
    for (std::size_t i = 0; i < left.size(); ++i)
        if (!json_equal(left[i], right[i])) return false;
    return true;
}

inline bool contains(const Array& values, const Value& value) {
    return std::any_of(values.begin(), values.end(), [&](const Value& item) { return json_equal(item, value); });
}

// Ordering of JSON scalars and lists: numbers by value, strings bytewise, lists lexicographically.
inline int json_compare(const Value& a, const Value& b) {
    double x, y;
    if (numeric(a, x) && numeric(b, y)) return x < y ? -1 : y < x ? 1 : 0;
    if (auto* s = std::get_if<std::string>(&a.data)) {
        const std::string& t = as_text(b);
        return *s < t ? -1 : t < *s ? 1 : 0;
    }
    if (is_list(a)) {
        const Array &l = items(a), &r = items(b);
        for (std::size_t i = 0; i < std::min(l.size(), r.size()); ++i)
            if (int c = json_compare(l[i], r[i])) return c;
        return l.size() < r.size() ? -1 : r.size() < l.size() ? 1 : 0;
    }
    if (is_null(a) && is_null(b)) return 0;
    fail("Values of different kinds have no order");
}

// ---- numbers with integer or real kinds: integer op integer stays an integer, anything else is real.

inline Value value(const Num& num) {
    if (num.integral) return integer_value(static_cast<std::int64_t>(num.value));
    return real(num.value);
}

inline Value numbers(const std::vector<Num>& values) {
    Array out;
    out.reserve(values.size());
    for (const Num& v : values) out.push_back(value(v));
    return array(std::move(out));
}

inline Num add(const Num& a, const Num& b) { return {a.value + b.value, a.integral && b.integral}; }
inline Num sub(const Num& a, const Num& b) { return {a.value - b.value, a.integral && b.integral}; }
inline Num mul(const Num& a, const Num& b) { return {a.value * b.value, a.integral && b.integral}; }
inline Num whole(std::int64_t v) { return {static_cast<double>(v), true}; }
inline Num flt(double v) { return {v, false}; }

// max(a, b) keeps a unless b is strictly larger; min keeps a unless b is strictly smaller.
inline Num num_max(const Num& a, const Num& b) { return b.value > a.value ? b : a; }
inline Num num_min(const Num& a, const Num& b) { return b.value < a.value ? b : a; }

// Truthiness: null, false, 0, 0.0 and empty strings, lists and objects are false.
inline bool is_truthy(const Value& value) {
    double number;
    if (numeric(value, number)) return number != 0;
    if (is_null(value)) return false;
    if (auto* text_value = std::get_if<std::string>(&value.data)) return !text_value->empty();
    if (is_list(value)) return !items(value).empty();
    return !fields(value).empty();
}

}  // namespace pkc
