// The checkpoint store (io/store.hpp): save is archive(encode(report)) then publish, and patch is
// archive(encode(changes)) then publish_patch.
#include "pkc/io/store.hpp"

#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <string>

#include <gtest/gtest.h>
#include <zlib.h>

#include "pkc/canonical.hpp"
#include "pkc/io/checkpoint_store.hpp"
#include "support/process.hpp"
#include "support/values.hpp"

namespace pkc {
namespace {

using test::json;
using test::key;
using test::json_eq;

using test::StoreCase;

using CheckpointStoreTests = StoreCase;

CheckpointStore::Archived archive(CheckpointStore& store, const Value& report) {
    return store.archive([&](CheckpointEncoder& e) { return e.encode(report); });
}

// Saves `report`; the number of new objects it stored.
std::int64_t save(CheckpointStore& store, const Value& report) {
    const CheckpointStore::Archived a = archive(store, report);
    store.publish(a.root);
    return a.new_objects;
}

void patch(CheckpointStore& store, const std::string& base, const Value& changes) {
    store.publish_patch(base, archive(store, changes).root);
}

std::string database(const std::filesystem::path& path) { return path.string() + ".store.sqlite3"; }

std::string gzip_compress(const std::string& data) {
    z_stream z{};
    if (deflateInit2(&z, 9, Z_DEFLATED, 15 + 16, 8, Z_DEFAULT_STRATEGY) != Z_OK) throw std::runtime_error("deflateInit2");
    std::string out(deflateBound(&z, static_cast<uLong>(data.size())) + 32, '\0');
    z.next_in = reinterpret_cast<Bytef*>(const_cast<char*>(data.data()));
    z.avail_in = static_cast<uInt>(data.size());
    z.next_out = reinterpret_cast<Bytef*>(out.data());
    z.avail_out = static_cast<uInt>(out.size());
    if (deflate(&z, Z_FINISH) != Z_STREAM_END) throw std::runtime_error("deflate");
    out.resize(z.total_out);
    deflateEnd(&z);
    return out;
}

void write_bytes(const std::filesystem::path& path, const std::string& bytes) {
    std::ofstream(path, std::ios::binary) << bytes;
}

// value with the item at `path` replaced.
Value replaced(const Value& value, const Array& path, std::size_t depth, const Value& item) {
    if (depth == path.size()) return item;
    const Value& part = path[depth];
    if (const auto* index = std::get_if<std::int64_t>(&part.data)) {
        Array copy = items(value);
        copy.at(static_cast<std::size_t>(*index)) = replaced(copy.at(static_cast<std::size_t>(*index)), path, depth + 1, item);
        return array(copy);
    }
    return object(with(fields(value), as_text(part), replaced(key(value, as_text(part)), path, depth + 1, item)));
}

TEST_F(CheckpointStoreTests, LosslessSharingWithoutMutableAliases) {
    const Value shared = object({{"array", array(Array(200, json("[0.1, -2.0, 3.0]")))},
                                 {"literal", json(R"(["r", "not-a-reference"])")},
                                 {"escaped", json(R"({"format": "pkc-checkpoint-store"})")}});
    const Value report = object({{"a", shared}, {"b", json(dumps(shared, false, false))},
                                 {"special", json(R"(["d", [["r", "fake"]]])")}, {"unicode", text("\xe2\x9b\x8f")},
                                 {"empty", json("{}")}, {"number", integer_value(123)}});
    {
        CheckpointStore store(path.string());
        const std::int64_t first = save(store, report);
        const auto size = std::filesystem::file_size(database(path));
        const std::int64_t again = save(store, report);
        EXPECT_GT(first, 0);
        EXPECT_EQ(0, again);
        EXPECT_EQ(size, std::filesystem::file_size(database(path)));
    }
    Value restored = read_report(path.string());
    EXPECT_TRUE(json_eq(report, restored));
    // Decoded containers are never shared, so changing one leaves the other untouched.
    restored = replaced(restored, items(json(R"(["a", "array", 0, 0])")), 0, integer_value(999));
    EXPECT_TRUE(json_eq(shared, key(restored, "b")));
    EXPECT_TRUE(json_eq(json("0.1"), items(items(key(key(restored, "a"), "array")).at(1)).at(0)));
}

TEST_F(CheckpointStoreTests, ChangesAreDetectedAcrossSavesAndReopening) {
    Value report = object({{"queue", array({object({{"rows", array(Array(1000, real(0.0)))}})})},
                           {"seen", array({text(std::string(3000, 'x'))})}});
    {
        CheckpointStore store(path.string());
        save(store, report);
        report = replaced(report, items(json(R"(["queue", 0, "rows", 0])")), 0, real(42.0));
        save(store, report);
    }
    EXPECT_TRUE(json_eq(report, read_report(path.string())));
    CheckpointStore store(path.string());
    EXPECT_EQ(0, save(store, report));
}

TEST_F(CheckpointStoreTests, FailedManifestPublicationPreservesPreviousCommittedRoot) {
    {
        CheckpointStore store(path.string());
        save(store, json(R"({"accepted": "old"})"));
        // The manifest's temporary file cannot be written: the publication fails after its objects commit.
        const std::filesystem::path temporary = path.string() + ".tmp";
        std::filesystem::create_directory(temporary);
        EXPECT_THROW(save(store, json(R"({"accepted": "new"})")), std::filesystem::filesystem_error);
        std::filesystem::remove(temporary);
        EXPECT_TRUE(json_eq(json(R"({"accepted": "old"})"), read_report(path.string())));
        save(store, json(R"({"accepted": "new"})"));
    }
    EXPECT_TRUE(json_eq(json(R"({"accepted": "new"})"), read_report(path.string())));
}

TEST_F(CheckpointStoreTests, AFailedArchiveStoresNoneOfItsObjects) {
    const Value old = json(R"({"accepted": "old"})"), next = object({{"log", array({text(std::string(4000, 'x'))})}});
    CheckpointStore store(path.string());
    save(store, old);
    const std::size_t before = store.size();
    std::string written;
    EXPECT_THROW(store.archive([&](CheckpointEncoder& e) -> std::string {
        e.encode(next);  // its long string is written, then the encoding fails
        written = e.remember("[\"j\",1]");
        EXPECT_TRUE(store.known(written));
        throw std::runtime_error("stopped");
    }), std::runtime_error);
    EXPECT_FALSE(store.known(written));
    EXPECT_EQ(before, store.size());
    EXPECT_TRUE(json_eq(old, read_report(path.string())));
    EXPECT_GT(save(store, next), 0);  // the failed archive's objects are new again
    EXPECT_TRUE(json_eq(next, read_report(path.string())));
}

TEST_F(CheckpointStoreTests, LegacyAndCompanionErrors) {
    for (const char* name : {"old.json", "old.json.gz"}) {
        const std::filesystem::path legacy = directory.path() / name;
        const std::string data = dumps(json(R"({"searchState": {"version": 5}})"), false, false);
        write_bytes(legacy, legacy.extension() == ".gz" ? gzip_compress(data) : data);
        EXPECT_TRUE(json_eq(json(R"({"searchState": {"version": 5}})"), read_report(legacy.string())));
    }
    {
        CheckpointStore store(path.string());
        save(store, json(R"({"pending": [1, 2]})"));
    }
    const Value manifest = read_json(path.string());
    write_bytes(path, gzip_compress(dumps(object(with(fields(manifest), "storeId", text("wrong"))), false, false)));
    try {
        read_report(path.string());
        ADD_FAILURE() << "read_report accepted a manifest of another store";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("does not match")) << error.what();
    }
    std::filesystem::remove(database(path));
    try {
        read_report(path.string());
        ADD_FAILURE() << "read_report accepted a manifest without its database";
    } catch (const std::invalid_argument& error) {
        EXPECT_NE(std::string::npos, std::string(error.what()).find("Missing checkpoint companion")) << error.what();
    }
}

TEST_F(CheckpointStoreTests, PatchAndCompactionKeepNeededRoots) {
    CheckpointStore store(path.string());
    const std::string base = archive(store, object({{"unchanged", object({{"log", array({text(std::string(4000, 'x'))})}})},
                                                   {"candidate", kNull}}))
                                 .root;
    patch(store, base, json(R"([[["candidate"], {"objective": 1.0}]])"));
    store.compact();
    EXPECT_TRUE(json_eq(json(R"({"objective": 1.0})"), key(read_report(path.string()), "candidate")));
    patch(store, base, json(R"([[["candidate"], {"objective": 2.0}]])"));
    EXPECT_TRUE(json_eq(json(R"({"objective": 2.0})"), key(read_report(path.string()), "candidate")));
    save(store, json(R"({"final": true})"));
    store.compact();
    EXPECT_TRUE(json_eq(json(R"({"final": true})"), read_report(path.string())));
    EXPECT_LT(store.size(), 5u);
}

}  // namespace
}  // namespace pkc
