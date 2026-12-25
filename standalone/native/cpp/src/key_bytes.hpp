// The bytes a typed value is hashed by when a digest of it is a key, without building its JSON.
// Used for the program keys, a problem's hash and a coefficient request's key.
#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <initializer_list>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <string_view>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include "codec.hpp"

namespace pkc::codec {

// A describe() visitor that appends a record's fields to `bytes`. Different values of one type never give the same
// bytes: whatever varies in size has its length, count or presence first. Enums count by their saved names, so
// reordering one changes no key. JSON inside a record does not compile: give it a type.
class KeyBytes {
public:
    KeyBytes() = default;
    // Leaves out the outermost record's fields named here; a nested record keeps every field.
    explicit KeyBytes(std::initializer_list<std::string_view> skipped) : skipped_(skipped) {}

    template <class T>
    void req(const char* key, const T& value) {
        if (!skips(key)) nested(value);
    }
    template <class T>
    void opt(const char* key, const std::optional<T>& value) {
        if (!skips(key)) nested(value);
    }
    template <class T>
    void opt(const char* key, const std::shared_ptr<const T>& value) {
        if (skips(key)) return;
        add(value != nullptr);
        if (value) nested(*value);
    }
    template <class T>
    void extra(const OrderedMap<T>& map) {
        nested(map);
    }

    // The fields of `record`, less the skipped ones.
    template <class T>
    void fields(const T& record) {
        describe(record, *this, static_cast<T*>(nullptr));
    }

    // Bytes of a fixed size, or already told apart: a raw hash, another KeyBytes' content.
    void append(std::string_view raw) { bytes += raw; }

    void add(bool value) { bytes.push_back(value ? 1 : 0); }
    void add(std::int64_t value) { number(value); }
    void add(double value) {
        if (!std::isfinite(value)) throw std::invalid_argument("a key has no NaN or infinity");
        number(value);
    }
    void add(const std::string& value) { text(value); }
    template <class T>
    std::enable_if_t<std::is_enum_v<T>> add(T value) {
        text(enum_name(value));
    }
    template <class T>
    std::enable_if_t<IsTextCoded<T>::value> add(const T& value) {
        text(TextCodec<T>::to_text(value));
    }
    template <class T>
    std::enable_if_t<IsRecord<T>::value> add(const T& record) {
        fields(record);
    }
    template <class T>
    void add(const std::optional<T>& value) {
        add(value.has_value());
        if (value) add(*value);
    }
    template <class T>
    void add(const std::shared_ptr<T>& value) {  // by content; a required one is never null
        if (!value) throw std::logic_error("key: a required shared record is null");
        add(*value);
    }
    template <class T>
    void add(const std::vector<T>& values) {
        count(values.size());
        for (const auto& value : values) add(static_cast<const T&>(value));  // a vector<bool> gives proxies
    }
    template <class T, std::size_t N>
    void add(const std::array<T, N>& values) {
        for (const T& value : values) add(value);
    }
    template <class... T>
    void add(const std::tuple<T...>& values) {
        std::apply([&](const auto&... item) { (add(item), ...); }, values);
    }
    template <class... T>
    void add(const std::variant<T...>& value) {
        count(value.index());
        std::visit([&](const auto& alternative) { add(alternative); }, value);
    }
    void add(const Anchors& anchors) {
        count(anchors.size());
        for (const auto& [key, value] : anchors) {
            add(key);
            add(value);
        }
    }
    template <class T, class K>
    void add(const OrderedMap<T, K>& map) {
        count(map.items.size());
        for (const auto& [key, value] : map.items) {
            add(key);
            add(value);
        }
    }

    void count(std::size_t n) { number(static_cast<std::int64_t>(n)); }

    std::string bytes;

private:
    // Fields are skipped by name in the outermost record only.
    template <class T>
    void nested(const T& value) {
        std::vector<std::string_view> outer;
        outer.swap(skipped_);
        add(value);
        skipped_.swap(outer);
    }

    void text(std::string_view value) {
        count(value.size());
        bytes += value;
    }
    template <class T>
    void number(T value) {
        static_assert(sizeof value == 8);
        bytes.append(reinterpret_cast<const char*>(&value), sizeof value);
    }
    bool skips(std::string_view key) const {
        return std::find(skipped_.begin(), skipped_.end(), key) != skipped_.end();
    }

    std::vector<std::string_view> skipped_;
};

}  // namespace pkc::codec
