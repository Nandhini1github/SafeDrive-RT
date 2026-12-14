#include "aeb.hpp"
#include <cmath>
#include <iomanip>
#include <iostream>
#include <optional>
#include <string>
#include <vector>

namespace {
using namespace safedrive;

enum class Scenario { clear, approach, missing, stale };
struct Case {
    const char* name;
    Scenario scenario;
    std::vector<State> expected;
};
const std::vector<Case> cases = {
    {"clear", Scenario::clear, {State::safe}},
    {"approach", Scenario::approach, {State::safe, State::warning, State::brake}},
    {"missing", Scenario::missing, {State::fault}},
    {"stale", Scenario::stale, {State::safe, State::fault, State::safe}}
};

bool run(const Case& c, bool trace) {
    double speed = initial_speed;
    double gap = c.scenario == Scenario::approach ? 60.0 : 250.0;
    std::optional<Sample> latest;
    State previous = State::safe;
    std::vector<State> transitions;
    bool valid = true;
    std::cout << "\n" << c.name << " (simulated time)\n"
              << "time_ms speed_m/s gap_m age_ms state brake_cmd\n";
    for (int now = 0; now < 6000; now += step_ms) {
        const bool paused = c.scenario == Scenario::stale && now >= 1000 && now < 1800;
        if (c.scenario != Scenario::missing && !paused) latest = Sample{now, speed, gap};
        const State state = decide(now, latest, previous);
        const bool braking = state == State::brake || state == State::fault;
        const bool changed = transitions.empty() || transitions.back() != state;
        if (changed) transitions.push_back(state);
        if (trace || changed) {
            std::cout << now << ' ' << std::fixed << std::setprecision(2) << speed
                      << ' ' << gap << ' ' << (latest ? std::to_string(now - latest->time_ms) : "-")
                      << ' ' << label(state) << ' ' << (braking ? "ON" : "OFF") << '\n';
        }
        // Last good sample at 900 ms. Age 200 is valid, age 300 trips the fault.
        if (c.scenario == Scenario::stale)
            valid &= (state == State::fault) == (now >= 1200 && now < 1800);
        advance(speed, gap, braking);
        previous = state;
    }
    valid &= transitions == c.expected && gap > 0;
    switch (c.scenario) {
    case Scenario::clear: valid &= speed == initial_speed && std::abs(gap - 160.0) < 1e-8; break;
    case Scenario::approach: valid &= speed == 0 && gap >= clearance; break;
    case Scenario::missing: valid &= speed == 0; break;
    case Scenario::stale: valid &= std::abs(speed - 11.4) < 1e-8; break;
    }
    std::cout << "end_ms=6000 speed_m/s=" << speed << " gap_m=" << gap
              << " check=" << (valid ? "PASS" : "FAIL") << '\n';
    return valid;
}
} // namespace

int main(int argc, char** argv) {
    const std::string selected = argc > 1 ? argv[1] : "all";
    const bool trace = argc == 3 && std::string(argv[2]) == "--trace";
    if (argc <= 2 || trace) {
        bool matched = false;
        bool passed = true;
        for (const auto& c : cases) {
            if (selected == "all" || selected == c.name) {
                matched = true;
                if (!run(c, trace)) passed = false;
            }
        }
        if (matched) return passed ? 0 : 1;
    }
    std::cerr << "Usage: safedrive_sim [all|clear|approach|missing|stale] [--trace]\n";
    return 2;
}
