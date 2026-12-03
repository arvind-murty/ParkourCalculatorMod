// Canonical JSON (sorted keys, ASCII-escaped strings, ", " and ": " separators, no NaN or infinity) and its SHA-256
// hex digest: the identity of scenes, programs, requests and proofs.
#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>

#include "pkc/value.hpp"

namespace pkc {

std::string canonical_json(const Value& value);  // throws std::invalid_argument on NaN/infinity
// JSON text, keys sorted by code point when sort_keys, "," and ":" separators when compact.
std::string dumps(const Value& value, bool sort_keys, bool compact);
std::string json_quote(std::string_view text);  // quoted ASCII-escaped JSON string literal
// JSON text indented by `indent` spaces per level.
std::string dumps_indented(const Value& value, int indent);
// Parses JSON text; malformed text throws std::invalid_argument.
Value loads(std::string_view text);
std::string float_text(double value);            // shortest round-trip text of a finite double
std::array<std::uint8_t, 32> sha256(std::string_view data);
std::string sha256_hex(std::string_view data);  // lowercase hex
std::string digest(const Value& value);          // lowercase hex of sha256(canonical_json(value))
// `prefix`, ":" and the digest of an encoded record without its "id", the id a record carries of its own content.
std::string content_id(const char* prefix, const Value& record);

}  // namespace pkc
