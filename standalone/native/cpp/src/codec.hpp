// Strict conversion between typed records and JSON values. Each record lists its fields once in a describe() overload
// in namespace pkc::codec, found by argument-dependent lookup; Reader and Writer walk that list to decode and encode,
// so the two directions cannot disagree. A record marks itself with PKC_RECORD; a key no field claims is an error.
#pragma once

#include <algorithm>
#include <array>
#include <cstdint>
#include <cstring>
#include <map>
#include <typeinfo>
#include <unordered_map>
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

#include "pkc/ordered_map.hpp"
#include "pkc/program.hpp"
#include "pkc/value.hpp"

namespace pkc::codec {

// Largest magnitude where a double holds every integer exactly.
inline constexpr std::int64_t kExactInteger = std::int64_t{1} << 53;

// Where a decode is in the input, rendered only when it fails: building the
// string for every field cost more than the decode itself.
struct Path {
    const Path* parent = nullptr;
    std::string_view key;
    std::size_t index = 0;
    bool is_index = false;

    std::string str() const {
        if (!parent) return std::string(key);
        return parent->str() + (is_index ? "[" + std::to_string(index) + "]" : "." + std::string(key));
    }
};

inline Path child(const Path& parent, std::string_view key) { return {&parent, key}; }
inline Path element(const Path& parent, std::size_t index) { return {&parent, {}, index, true}; }

[[noreturn]] inline void fail(const Path& path, const std::string& problem) {
    throw std::invalid_argument(path.str() + ": " + problem);
}

template <class T>
const T& as(const Value& value, const Path& path, const char* expected) {
    if (auto* held = std::get_if<T>(&value.data)) return *held;
    fail(path, std::string("expected ") + expected);
}

template <class T>
struct IsRecord : std::false_type {};
template <class T>
struct EnumNames;
#define PKC_RECORD(T) \
    template <>       \
    struct IsRecord<T> : std::true_type {}

// A record whose JSON an active EncodeMemo reuses while the record is unchanged.
template <class T>
struct IsMemoized : std::false_type {};
#define PKC_MEMOIZED(T) \
    template <>         \
    struct IsMemoized<T> : std::true_type {}

// A value saved as one JSON string in its own text form (a key): TextCodec<T> gives to_text and from_text.
template <class T>
struct TextCodec;
template <class T>
struct IsTextCoded : std::false_type {};

template <class T>
struct IsOptional : std::false_type {};
template <class T>
struct IsOptional<std::optional<T>> : std::true_type {};
#define PKC_TEXT_CODED(T) \
    template <>           \
    struct IsTextCoded<T> : std::true_type {}

// Declared up front because records and containers nest in each other.
template <class T>
std::enable_if_t<IsTextCoded<T>::value> decode(const Value& value, T& out, const Path& path);
template <class T>
std::enable_if_t<IsTextCoded<T>::value, Value> encode(const T& value);
template <class T>
std::enable_if_t<IsRecord<T>::value> decode(const Value& value, T& out, const Path& path);
template <class T>
std::enable_if_t<std::is_enum_v<T>> decode(const Value& value, T& out, const Path& path);
template <class T>
void decode(const Value& value, std::optional<T>& out, const Path& path);
template <class T>
void decode(const Value& value, std::vector<T>& out, const Path& path);
template <class T, std::size_t N>
void decode(const Value& value, std::array<T, N>& out, const Path& path);
template <class... T>
void decode(const Value& value, std::tuple<T...>& out, const Path& path);
template <class... T>
void decode(const Value& value, std::variant<T...>& out, const Path& path);
template <class T>
void decode(const Value& value, std::shared_ptr<T>& out, const Path& path);
template <class T>
void decode(const Value& value, std::shared_ptr<const T>& out, const Path& path);
template <class T, class K>
void decode(const Value& value, OrderedMap<T, K>& out, const Path& path);
template <class K, class T>
void decode(const Value& value, std::multimap<K, T>& out, const Path& path);
template <class T>
std::enable_if_t<IsRecord<T>::value, Value> encode(const T& record);
template <class T>
std::enable_if_t<std::is_enum_v<T>, Value> encode(const T& value);
template <class T>
Value encode(const std::optional<T>& value);
template <class T>
Value encode(const std::vector<T>& values);
template <class T, std::size_t N>
Value encode(const std::array<T, N>& values);
template <class... T>
Value encode(const std::tuple<T...>& values);
template <class... T>
Value encode(const std::variant<T...>& value);
template <class T>
Value encode(const std::shared_ptr<T>& value);
template <class T, class K>
Value encode(const OrderedMap<T, K>& map);
template <class K, class T>
Value encode(const std::multimap<K, T>& map);

inline void decode(const Value& value, bool& out, const Path& path) { out = as<bool>(value, path, "boolean"); }

inline void decode(const Value& value, std::int64_t& out, const Path& path) {
    out = as<std::int64_t>(value, path, "integer");
}

inline void decode(const Value& value, double& out, const Path& path) {
    if (auto* integer = std::get_if<std::int64_t>(&value.data)) {
        if (*integer > kExactInteger || *integer < -kExactInteger) fail(path, "integer outside the exact double range");
        out = {static_cast<double>(*integer)};
    } else {
        out = {as<double>(value, path, "number")};
    }
}

inline void decode(const Value& value, std::string& out, const Path& path) {
    out = as<std::string>(value, path, "string");
}

template <class T>
std::enable_if_t<IsTextCoded<T>::value> decode(const Value& value, T& out, const Path& path) {
    try {
        out = TextCodec<T>::from_text(as<std::string>(value, path, "string"));
    } catch (const std::invalid_argument& error) {
        fail(path, error.what());
    }
}

template <class T>
std::enable_if_t<std::is_enum_v<T>> decode(const Value& value, T& out, const Path& path) {
    const std::string& name = as<std::string>(value, path, "string");
    for (const auto& [entry, label] : EnumNames<T>::values)
        if (name == label) {
            out = entry;
            return;
        }
    fail(path, "unknown enum name " + name);
}

inline void decode(const Value& value, Value& out, const Path&) { out = value; }

inline void decode(const Value& value, Anchors& out, const Path& path) {
    for (const auto& [key, item] : *as<std::shared_ptr<const Object>>(value, path, "object"))
        out[key] = as<std::int64_t>(item, child(path, key), "integer");
}

// An optional value is JSON null when empty; a field that omits its key instead uses opt.
template <class T>
void decode(const Value& value, std::optional<T>& out, const Path& path) {
    if (std::holds_alternative<std::nullptr_t>(value.data)) {
        out.reset();
    } else {
        decode(value, out.emplace(), path);
    }
}

template <class T>
void decode(const Value& value, std::vector<T>& out, const Path& path) {
    const auto& items = *as<std::shared_ptr<const Array>>(value, path, "list");
    out.clear();
    out.reserve(items.size());
    for (std::size_t i = 0; i < items.size(); ++i) {
        T item{};
        decode(items[i], item, element(path, i));
        out.push_back(std::move(item));
    }
}

template <class T, std::size_t N>
void decode(const Value& value, std::array<T, N>& out, const Path& path) {
    const auto& items = *as<std::shared_ptr<const Array>>(value, path, "list");
    if (items.size() != N) fail(path, "expected " + std::to_string(N) + " items");
    for (std::size_t i = 0; i < N; ++i) decode(items[i], out[i], element(path, i));
}

// A tuple is a fixed-length list of differently typed items.
template <class... T>
void decode(const Value& value, std::tuple<T...>& out, const Path& path) {
    const auto& items = *as<std::shared_ptr<const Array>>(value, path, "list");
    if (items.size() != sizeof...(T)) fail(path, "expected " + std::to_string(sizeof...(T)) + " items");
    std::size_t i = 0;
    std::apply([&](auto&... item) { ((decode(items[i], item, element(path, i)), ++i), ...); }, out);
}

// A variant's value decodes as exactly one of its alternatives.
template <class... T>
void decode(const Value& value, std::variant<T...>& out, const Path& path) {
    int matches = 0;
    const auto attempt = [&](auto alternative) {
        try {
            decode(value, alternative, path);
        } catch (const std::invalid_argument&) {
            return;
        }
        if (++matches == 1) out = std::move(alternative);
    };
    (attempt(T{}), ...);
    if (matches == 0) fail(path, "matches no alternative");
    if (matches > 1) fail(path, "matches more than one alternative");
}

// A shared object decodes fresh: decoded objects are never shared, as after a JSON round trip.
template <class T>
void decode(const Value& value, std::shared_ptr<T>& out, const Path& path) {
    auto decoded = std::make_shared<T>();
    decode(value, *decoded, path);
    out = std::move(decoded);
}

template <class T>
void decode(const Value& value, std::shared_ptr<const T>& out, const Path& path) {
    auto decoded = std::make_shared<T>();
    decode(value, *decoded, path);
    out = std::move(decoded);
}

template <class T, class K>
void decode(const Value& value, OrderedMap<T, K>& out, const Path& path) {
    const auto& fields = *as<std::shared_ptr<const Object>>(value, path, "object");
    out.items.clear();
    out.items.reserve(fields.size());
    for (const auto& [key, item] : fields) {
        T decoded{};
        decode(item, decoded, child(path, key));
        if constexpr (std::is_same_v<K, std::string>) {
            out.items.emplace_back(key, std::move(decoded));
        } else {
            K typed{};
            decode(Value{key}, typed, child(path, key));
            out.items.emplace_back(std::move(typed), std::move(decoded));
        }
    }
}

// A multimap is a list of [key, item] in its order, which keeps equal keys in theirs.
template <class K, class T>
void decode(const Value& value, std::multimap<K, T>& out, const Path& path) {
    const auto& items = *as<std::shared_ptr<const Array>>(value, path, "list");
    out.clear();
    for (std::size_t i = 0; i < items.size(); ++i) {
        std::tuple<K, T> entry;
        decode(items[i], entry, element(path, i));
        out.emplace(std::move(std::get<0>(entry)), std::move(std::get<1>(entry)));
    }
}

class Reader {
public:
    Reader(const Value& value, const Path& path)
        : fields_(*as<std::shared_ptr<const Object>>(value, path, "object")),
          path_(path),
          used_(fields_.size()) {}

    template <class T>
    void req(const char* key, T& out) {
        const Value* value = find(key);
        if (!value) fail(path_, std::string("missing key ") + key);
        decode(*value, out, child(path_, key));
    }

    // An omitted key, or a null one, leaves the field empty (the Writer omits it). A field that is optional inside too
    // (absent, null or a value) keeps a null as its inner empty value.
    template <class T>
    void opt(const char* key, std::optional<T>& out) {
        out.reset();
        const Value* value = find(key);
        if (!value) return;
        if constexpr (!IsOptional<T>::value)
            if (std::holds_alternative<std::nullptr_t>(value->data)) return;
        decode(*value, out.emplace(), child(path_, key));
    }

    // A shared immutable record: absent when null.
    template <class T>
    void opt(const char* key, std::shared_ptr<const T>& out) {
        out.reset();
        if (const Value* value = find(key)) decode(*value, out, child(path_, key));
    }

    // Every key the other fields leave, decoded as T: a record's open-ended entries (counters by name). It is the last
    // field a describe names.
    template <class T>
    void extra(OrderedMap<T>& out) {
        out.items.clear();
        for (std::size_t i = 0; i < fields_.size(); ++i)
            if (!used_[i]) {
                used_[i] = true;
                decode(fields_[i].second, out.items.emplace_back(fields_[i].first, T{}).second,
                       child(path_, fields_[i].first.c_str()));
            }
    }

    void finish() const {
        for (std::size_t i = 0; i < fields_.size(); ++i)
            if (!used_[i]) fail(path_, "unknown key " + fields_[i].first);
    }

private:
    const Value* find(const char* key) {
        for (std::size_t i = 0; i < fields_.size(); ++i) {
            if (fields_[i].first == key) {
                used_[i] = true;
                return &fields_[i].second;
            }
        }
        return nullptr;
    }

    const Object& fields_;
    const Path& path_;
    std::vector<bool> used_;
};

inline Value encode(bool value) { return {value}; }
inline Value encode(std::int64_t value) { return {value}; }
inline Value encode(double value) { return {value}; }
inline Value encode(const std::string& value) { return {value}; }
inline Value encode(const Value& value) { return value; }

template <class T>
std::enable_if_t<std::is_enum_v<T>, std::string_view> enum_name(T value) {
    for (const auto& [entry, name] : EnumNames<T>::values)
        if (value == entry) return name;
    throw std::invalid_argument("unknown enum value");
}

template <class T>
std::enable_if_t<std::is_enum_v<T>, Value> encode(const T& value) {
    return {std::string(enum_name(value))};
}

template <class T>
std::enable_if_t<IsTextCoded<T>::value, Value> encode(const T& value) {
    return {TextCodec<T>::to_text(value)};
}

inline Value encode(const Anchors& anchors) {
    auto object = std::make_shared<Object>();
    for (const auto& [key, value] : anchors) object->emplace_back(key, Value{value});
    return {std::shared_ptr<const Object>(std::move(object))};
}

template <class T>
Value encode(const std::optional<T>& value) {
    if (!value) return {nullptr};
    return encode(*value);
}

template <class T>
Value encode(const std::vector<T>& values) {
    auto array = std::make_shared<Array>();
    array->reserve(values.size());
    for (std::size_t i = 0; i < values.size(); ++i) array->push_back(encode(static_cast<const T&>(values[i])));
    return {std::shared_ptr<const Array>(std::move(array))};
}

inline Value encode(const std::vector<bool>& values) {
    auto array = std::make_shared<Array>();
    array->reserve(values.size());
    for (bool value : values) array->push_back({value});
    return {std::shared_ptr<const Array>(std::move(array))};
}

template <class T, std::size_t N>
Value encode(const std::array<T, N>& values) {
    auto array = std::make_shared<Array>();
    array->reserve(N);
    for (const auto& value : values) array->push_back(encode(value));
    return {std::shared_ptr<const Array>(std::move(array))};
}

template <class... T>
Value encode(const std::tuple<T...>& values) {
    auto array = std::make_shared<Array>();
    array->reserve(sizeof...(T));
    std::apply([&](const auto&... item) { (array->push_back(encode(item)), ...); }, values);
    return {std::shared_ptr<const Array>(std::move(array))};
}

template <class... T>
Value encode(const std::variant<T...>& value) {
    return std::visit([](const auto& alternative) { return encode(alternative); }, value);
}

// A required shared record (an optional one is a field's opt, which omits it when null).
template <class T>
Value encode(const std::shared_ptr<T>& value) {
    if (!value) throw std::logic_error("encode: a required shared record is null");
    return encode(*value);
}

template <class T, class K>
Value encode(const OrderedMap<T, K>& map) {
    auto object = std::make_shared<Object>();
    object->reserve(map.items.size());
    for (const auto& [key, value] : map.items) {
        if constexpr (std::is_same_v<K, std::string>)
            object->emplace_back(key, encode(value));
        else
            object->emplace_back(TextCodec<K>::to_text(key), encode(value));
    }
    return {std::shared_ptr<const Object>(std::move(object))};
}

template <class K, class T>
Value encode(const std::multimap<K, T>& map) {
    auto array = std::make_shared<Array>();
    array->reserve(map.size());
    for (const auto& [key, item] : map) array->push_back(encode(std::tie(key, item)));
    return {std::shared_ptr<const Array>(std::move(array))};
}

// Counts the fields a record writes so Writer allocates its object once.
class FieldCount {
public:
    template <class T>
    void req(const char*, const T&) {
        ++count;
    }

    template <class T>
    void opt(const char*, const std::optional<T>& value) {
        count += value.has_value();
    }

    template <class T>
    void opt(const char*, const std::shared_ptr<const T>& value) {
        count += value != nullptr;
    }

    template <class T>
    void extra(const OrderedMap<T>& map) {
        count += map.items.size();
    }

    std::size_t count = 0;
};

class Writer {
public:
    explicit Writer(std::size_t capacity) { fields_->reserve(capacity); }

    template <class T>
    void req(const char* key, const T& value) {
        fields_->emplace_back(key, encode(value));
    }

    template <class T>
    void opt(const char* key, const std::optional<T>& value) {
        if (value) fields_->emplace_back(key, encode(*value));
    }

    template <class T>
    void opt(const char* key, const std::shared_ptr<const T>& value) {
        if (value) fields_->emplace_back(key, encode(*value));
    }

    template <class T>
    void extra(const OrderedMap<T>& map) {
        for (const auto& [key, value] : map.items) fields_->emplace_back(key, encode(value));
    }

    Value done() { return {std::shared_ptr<const Object>(std::move(fields_))}; }

private:
    std::shared_ptr<Object> fields_ = std::make_shared<Object>();
};

// The 128-bit fingerprint of a value's fields, taken without building its JSON (EncodeMemo). A JSON value inside a
// record counts by its content when it is a scalar and by its container's identity otherwise: JSON is immutable, and
// the memo's entry keeps every container it fingerprinted alive, so no other container can reuse the address meanwhile.
class Fingerprint {
public:
    template <class T>
    void req(const char*, const T& value) {
        add(value);
    }

    template <class T>
    void opt(const char*, const std::optional<T>& value) {
        word(value.has_value());
        if (value) add(*value);
    }

    template <class T>
    void opt(const char*, const std::shared_ptr<const T>& value) {
        word(value != nullptr);
        if (value) add(value);
    }

    template <class T>
    void extra(const OrderedMap<T>& map) {
        add(map);
    }

    void add(bool value) { word(10 + value); }
    void add(std::int64_t value) { word(static_cast<std::uint64_t>(value)); }
    template <class T>
    std::enable_if_t<std::is_enum_v<T>> add(T value) {
        word(static_cast<std::uint64_t>(value));
    }
    template <class T>
    std::enable_if_t<IsTextCoded<T>::value> add(const T& value) {
        add(TextCodec<T>::to_text(value));
    }
    void add(double value) {
        std::uint64_t bits;
        static_assert(sizeof bits == sizeof value);
        std::memcpy(&bits, &value, sizeof bits);
        word(bits);
    }
    void add(const std::string& value) {
        word(value.size());
        for (std::size_t i = 0; i < value.size(); i += 8) {
            std::uint64_t chunk = 0;
            std::memcpy(&chunk, value.data() + i, std::min<std::size_t>(8, value.size() - i));
            word(chunk);
        }
    }
    void add(const Value& value) {
        word(value.data.index());
        if (const auto* b = std::get_if<bool>(&value.data)) word(*b);
        if (const auto* i = std::get_if<std::int64_t>(&value.data)) word(static_cast<std::uint64_t>(*i));
        if (const auto* d = std::get_if<double>(&value.data)) add(*d);
        if (const auto* s = std::get_if<std::string>(&value.data)) add(*s);
        if (const auto* o = std::get_if<std::shared_ptr<const Object>>(&value.data))
            word(reinterpret_cast<std::uintptr_t>(o->get()));
        if (const auto* a = std::get_if<std::shared_ptr<const Array>>(&value.data))
            word(reinterpret_cast<std::uintptr_t>(a->get()));
    }
    void add(const Anchors& anchors) {
        word(anchors.size());
        for (const auto& [key, value] : anchors) {
            add(key);
            add(value);
        }
    }
    template <class T>
    void add(const std::optional<T>& value) {
        word(value.has_value());
        if (value) add(*value);
    }
    template <class T>
    void add(const std::vector<T>& values) {
        word(values.size());
        for (const auto& value : values) add(static_cast<const T&>(value));
    }
    void add(const std::vector<bool>& values) {
        word(values.size());
        for (bool value : values) word(value);
    }
    template <class T, std::size_t N>
    void add(const std::array<T, N>& values) {
        for (const auto& value : values) add(value);
    }
    template <class... T>
    void add(const std::tuple<T...>& values) {
        std::apply([&](const auto&... item) { (add(item), ...); }, values);
    }
    template <class... T>
    void add(const std::variant<T...>& value) {
        word(value.index());
        std::visit([&](const auto& alternative) { add(alternative); }, value);
    }
    template <class T>
    void add(const std::shared_ptr<T>& value) {
        if (!value) throw std::logic_error("fingerprint: a required shared record is null");
        add(*value);
    }
    // A shared immutable record counts by its identity, like a JSON container; the fingerprint keeps it alive.
    template <class T>
    void add(const std::shared_ptr<const T>& value) {
        word(reinterpret_cast<std::uintptr_t>(value.get()));
        kept_.push_back(value);
    }
    template <class T, class K>
    void add(const OrderedMap<T, K>& map) {
        word(map.items.size());
        for (const auto& [key, value] : map.items) {
            add(key);
            add(value);
        }
    }
    template <class T>
    std::enable_if_t<IsRecord<T>::value> add(const T& record) {
        describe(record, *this, static_cast<T*>(nullptr));
    }

    std::pair<std::uint64_t, std::uint64_t> value() const { return {a_, b_}; }
    std::vector<std::shared_ptr<const void>> take_kept() { return std::move(kept_); }

    void word(std::uint64_t x) {
        a_ = mix(a_ ^ x);
        b_ = mix((b_ << 21 | b_ >> 43) + x * 0xC2B2AE3D27D4EB4FULL);
    }

private:
    static std::uint64_t mix(std::uint64_t z) {  // splitmix64's finalizer
        z += 0x9E3779B97F4A7C15ULL;
        z = (z ^ (z >> 30)) * 0xBF58476D1CE4E5B9ULL;
        z = (z ^ (z >> 27)) * 0x94D049BB133111EBULL;
        return z ^ (z >> 31);
    }

    std::uint64_t a_ = 0x243F6A8885A308D3ULL, b_ = 0x13198A2E03707344ULL;
    std::vector<std::shared_ptr<const void>> kept_;
};

template <class T>
std::enable_if_t<IsRecord<T>::value, Value> encode_fields(const T& record);

// Gives a memoized record (PKC_MEMOIZED) the JSON it was last given while its fingerprint is unchanged, so an unchanged
// record keeps one JSON node across encodes: the checkpoint store caches what it encodes by node identity. Active on
// this thread while a UseMemo holds it.
class EncodeMemo {
public:
    template <class T>
    Value encode(const T& record) {
        Fingerprint print;
        print.word(typeid(T).hash_code());
        print.add(record);
        auto [entry, inserted] = entries_.try_emplace(print.value());
        if (inserted) {
            entry->second.json = encode_fields(record);
            entry->second.kept = print.take_kept();
        }
        entry->second.generation = generation_;
        return entry->second.json;
    }

    // Drops the entries no encode used since the previous call.
    void next_generation() {
        for (auto it = entries_.begin(); it != entries_.end();)
            it = it->second.generation == generation_ ? std::next(it) : entries_.erase(it);
        ++generation_;
    }

private:
    struct Key {
        std::size_t operator()(const std::pair<std::uint64_t, std::uint64_t>& key) const {
            return key.first ^ key.second;
        }
    };
    struct Entry {
        Value json;
        std::vector<std::shared_ptr<const void>> kept;  // the shared records the fingerprint counted by identity
        std::uint64_t generation = 0;
    };
    std::unordered_map<std::pair<std::uint64_t, std::uint64_t>, Entry, Key> entries_;
    std::uint64_t generation_ = 0;
};

inline EncodeMemo*& active_memo() {
    thread_local EncodeMemo* memo = nullptr;
    return memo;
}

// Makes `memo` the active memo of this thread for its lifetime.
class UseMemo {
public:
    explicit UseMemo(EncodeMemo& memo) : previous_(active_memo()) { active_memo() = &memo; }
    ~UseMemo() { active_memo() = previous_; }
    UseMemo(const UseMemo&) = delete;
    UseMemo& operator=(const UseMemo&) = delete;

private:
    EncodeMemo* previous_;
};

template <class T>
std::enable_if_t<IsRecord<T>::value> decode(const Value& value, T& out, const Path& path) {
    Reader reader(value, path);
    describe(out, reader, static_cast<T*>(nullptr));
    reader.finish();
}

template <class T>
std::enable_if_t<IsRecord<T>::value, Value> encode(const T& record) {
    if constexpr (IsMemoized<T>::value)
        if (EncodeMemo* memo = active_memo()) return memo->encode(record);
    return encode_fields(record);
}

template <class T>
std::enable_if_t<IsRecord<T>::value, Value> encode_fields(const T& record) {
    FieldCount fields;
    describe(record, fields, static_cast<T*>(nullptr));
    Writer writer(fields.count);
    describe(record, writer, static_cast<T*>(nullptr));
    return writer.done();
}

// A record decoded from a value at the root of `name`'s path.
template <class T>
T from_value(const Value& value, const char* name) {
    T out{};
    decode(value, out, Path{nullptr, name});
    return out;
}

}  // namespace pkc::codec
