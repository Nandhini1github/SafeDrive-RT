#pragma once
#include <algorithm>
#include <optional>

namespace safedrive {
constexpr int step_ms = 100;
constexpr int max_age_ms = 200;
constexpr double dt = step_ms / 1000.0;
constexpr double decel = 6.0;  // m/s^2
constexpr double clearance = 2.0;  // m
constexpr double initial_speed = 15.0;  // m/s

enum class State { safe, warning, brake, fault };
inline const char* label(State s) {
    switch (s) {
    case State::safe: return "SAFE";
    case State::warning: return "WARNING";
    case State::brake: return "BRAKE";
    case State::fault: return "FAULT";
    }
    return "?";
}

struct Sample {
    int time_ms;
    double speed;
    double gap;
};

inline State decide(int now, const std::optional<Sample>& sample, State previous) {
    if (!sample || now - sample->time_ms > max_age_ms) return State::fault;
    // Hold a triggered obstacle stop for this stationary-obstacle scenario.
    if (previous == State::brake) return State::brake;
    const double v = sample->speed;
    const double stop_gap = clearance + v * dt + v * v / (2 * decel);
    if (sample->gap <= stop_gap) return State::brake;
    if (sample->gap <= stop_gap + v * 1.5) return State::warning;
    return State::safe;
}

inline void advance(double& speed, double& gap, bool braking) {
    const double moving_time = braking ? std::min(dt, speed / decel) : dt;
    gap -= speed * moving_time - (braking ? 0.5 * decel * moving_time * moving_time : 0.0);
    if (braking) speed = std::max(0.0, speed - decel * dt);
}
} // namespace safedrive
