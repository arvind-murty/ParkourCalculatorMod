#include "pkc/io/search_records.hpp"

#include <stdexcept>

#include "pkc/canonical.hpp"

namespace pkc {

SearchRecords::SearchRecords(const std::string& path, bool append)
    : out_(path, append ? std::ios::out | std::ios::app : std::ios::out | std::ios::trunc) {
    if (!out_) throw std::runtime_error("cannot write search records to " + path);
}

void SearchRecords::write(const Value& event) {
    out_ << canonical_json(event) << '\n';
    if (!out_) throw std::runtime_error("search records write failed");
}

}  // namespace pkc
