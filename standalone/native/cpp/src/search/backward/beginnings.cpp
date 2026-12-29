// Rows of moves from the player's own start, made as far as the lists that ask for them can use them.
#include "pkc/search/backward/beginnings.hpp"

#include <algorithm>
#include <optional>
#include <queue>

namespace pkc::backward {

Beginnings::Beginnings(const PlaceMoves& all, ListSolver& solver, const std::set<int>& without, const EarliestTicks& earliest,
                       std::function<void()> check)
    : all_(all), solver_(solver), without_(without), earliest_(earliest), check_(std::move(check)) {
    add({-1, -1, 0, {all_.start, 0}, Row::Solved::possible});
}

void Beginnings::add(Row row) {
    const int number = static_cast<int>(rows_.size());
    ending_[{row.at, row.ticks}].push_back(number);
    const auto useful = useful_.find(row.at);
    (useful != useful_.end() && row.ticks <= useful->second ? next_ : waiting_[row.at]).push_back(number);
    rows_.push_back(std::move(row));
}

void Beginnings::ask(const Request& request, std::int64_t cut) {
    if (!asked_.insert({request.state, request.tick, cut}).second) return;
    check_();
    // The latest ticks first, so a state is looked at again only when a later tick turns up.
    std::priority_queue<std::pair<std::int64_t, PlaceState>> later;
    const auto use = [&](const PlaceState& state, std::int64_t tick) {
        if (tick < 0 || tick < earliest_.at(state)) return;
        const auto [known, fresh] = useful_.emplace(state, tick);
        if (!fresh && tick <= known->second) return;
        known->second = tick;
        later.push({tick, state});
    };
    const auto each_before = [&](const PlaceState& state, const auto& visit) {
        for (const int id : all_.into[static_cast<std::size_t>(state.place)])
            if (!without_.count(id))
                for (const PlaceState& before : states_before(all_, all_.move(id), state)) visit(before, all_.move(id).ticks);
    };
    each_before(request.state, [&](const PlaceState& before, std::int64_t ticks) {
        if (request.tick - ticks < cut) use(before, request.tick - ticks);
    });
    while (!later.empty()) {
        const auto [tick, state] = later.top();
        later.pop();
        if (tick < useful_.at(state)) continue;
        if (const auto waiting = waiting_.find(state); waiting != waiting_.end()) {
            std::vector<int>& rows = waiting->second;
            const auto still = std::stable_partition(rows.begin(), rows.end(), [&, last = tick](int number) { return row(number).ticks > last; });
            next_.insert(next_.end(), still, rows.end());
            rows.erase(still, rows.end());
        }
        each_before(state, [&, end = tick](const PlaceState& before, std::int64_t ticks) { use(before, end - ticks); });
    }
}

void Beginnings::forget_requests() {
    asked_.clear();
    useful_.clear();
    for (const int number : next_) waiting_[row(number).at].push_back(number);
    next_.clear();
}

bool Beginnings::make(std::int64_t most) {
    const std::int64_t before = solved_;
    while (!next_.empty()) {
        if (solved_ - before > most) return false;
        const int number = next_.back();
        next_.pop_back();
        const PlaceState at = row(number).at;
        const std::int64_t ticks = row(number).ticks;
        const std::vector<int>& further = all_.out_of[static_cast<std::size_t>(at.place)];
        if (further.empty() || without_.count(row(number).move)) {  // for now
            waiting_[at].push_back(number);
            continue;
        }
        if (!possible(number)) continue;
        for (const int id : further) {  // also those left out now, as each row is made longer only once
            const std::optional<int> reached = anchor_after(all_, all_.move(id), at.reached);
            if (reached) add({number, id, ticks + all_.move(id).ticks, {all_.move(id).to, *reached}});
        }
    }
    return true;
}

std::vector<int> Beginnings::answers(const Request& request, std::int64_t cut) const {
    std::vector<int> out;
    if (const auto rows = ending_.find({request.state, request.tick}); rows != ending_.end() && request.tick >= cut)
        for (const int number : rows->second)
            if (const Row& r = row(number); r.before >= 0 && row(r.before).ticks < cut && r.solved != Row::Solved::impossible && !without_.count(r.move))
                out.push_back(number);
    return out;
}

bool Beginnings::possible(int number) {
    Row::Solved& solved = rows_[static_cast<std::size_t>(number)].solved;
    if (solved == Row::Solved::no) {
        check_();
        ++solved_;
        solved = solver_.possible(moves(number), players_begin(all_)) ? Row::Solved::possible : Row::Solved::impossible;
    }
    return solved == Row::Solved::possible;
}

std::vector<int> Beginnings::moves(int number) const {
    std::vector<int> out;
    for (; row(number).before >= 0; number = row(number).before) out.push_back(row(number).move);
    std::reverse(out.begin(), out.end());
    return out;
}

}  // namespace pkc::backward
