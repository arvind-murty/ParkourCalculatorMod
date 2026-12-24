// The checkpoint store's object encoding of a value tree: tagged objects with content keys, so equal subtrees are
// stored once. The store itself (SQLite, manifest, reading) is io/store.hpp.
#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <unordered_map>
#include <utility>
#include <vector>

#include "pkc/value.hpp"

namespace pkc {

// One store's encodings of the containers it has encoded, kept across archives. A container value is immutable, so
// while it lives its address names the same content; an entry watches it without keeping it alive and is dropped once
// it dies. An encoding's references name objects the store already holds; the store clears the cache whenever that may
// no longer hold (a failed archive, compaction). A snapshot encode drops the entries neither it nor the one before
// touched.
class EncodeCache {
public:
    const std::string* find(const void* identity);
    void store(const void* identity, const Value& container, const std::string& data);
    void begin_snapshot();
    void clear() { entries_.clear(); }
    std::size_t size() const { return entries_.size(); }

private:
    struct Entry {
        std::weak_ptr<const void> container;
        std::string data;
        std::uint64_t epoch = 0;
    };
    std::unordered_map<const void*, Entry> entries_;
    std::uint64_t epoch_ = 1;
};

class CheckpointEncoder {
public:
    // `store(key, data)` takes each object as soon as it is encoded, the same one again when it recurs; `cache`, when
    // given, is the store's encode cache.
    explicit CheckpointEncoder(std::function<void(const std::string& key, const std::string& data)> store,
                               EncodeCache* cache = nullptr);

    // Whether `value` is a short scalar or a container of at most 16 of them. A container of only flat items is encoded
    // as one JSON text, any other as a list or object of its items' encodings.
    static bool flat(const Value& value);

    std::string encode(const Value& value);  // a value's encoding; a reference once it reaches CHUNK_BYTES
    // The same encoding for a value that is dropped afterwards: neither it nor its parts are kept or looked up.
    std::string encode_once(const Value& value);
    std::string remember(const std::string& data);  // stores `data`; its key
    std::string reference(const std::string& key) const;  // ['r', key]
    // The object with its `key` entry replaced by references to objects already in the store.
    std::string encode_replacing(const Value& object, const std::string& key, const std::vector<std::string>& stored);
    // A list of references to stored objects.
    std::string references(const std::vector<std::string>& stored);
    // An object whose values are already encoded and are not all flat (a saved document's levels).
    std::string entries(const std::vector<std::pair<std::string, std::string>>& encoded);
    std::string list(const std::vector<std::string>& encoded);  // the same for a list
    std::string chunk(std::string data);  // a reference once `data` reaches CHUNK_BYTES

private:
    std::string encode(const Value& value, bool keep);

    std::function<void(const std::string&, const std::string&)> store_;
    EncodeCache* cache_ = nullptr;
    // Containers already encoded in this archive, each held so a temporary's address is never reused while it is named.
    std::unordered_map<const void*, std::pair<Value, std::string>> memo_;
};

}  // namespace pkc
