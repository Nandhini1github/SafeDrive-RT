#pragma once

#include "aeb.hpp"
#include <array>
#include <limits>

namespace safedrive {
struct BrakePlan {
    double command = 1.0; // Full brake if no candidate meets the constraints.
    bool feasible = false;
};

// Braking phase of the hybrid controller. Solve again from the next lidar sample.
inline BrakePlan plan_stop(double speed, double gap, double previous_brake) {
    constexpr double block_s = 0.7;
    constexpr std::array<double, 4> levels{0.25, 0.50, 0.75, 1.0};
    BrakePlan best;
    double best_cost = std::numeric_limits<double>::infinity();
    for (double first : levels) {
        for (double second : levels) {
            for (double third : levels) {
                double v = speed;
                double remaining = gap;
                double last = previous_brake;
                double cost = 0;
                for (double u : {first, second, third}) {
                    const double a = decel * u;
                    const double moving_s = std::min(block_s, v / a);
                    remaining -= v * moving_s - 0.5 * a * moving_s * moving_s;
                    v = std::max(0.0, v - a * block_s);
                    const double change = u - last;
                    cost += moving_s * u * u + 0.35 * change * change;
                    last = u;
                }
                // Gap decreases monotonically in this stationary-conflict model.
                if (v < 1e-6 && remaining >= clearance && cost < best_cost) {
                    best = {first, true};
                    best_cost = cost;
                }
            }
        }
    }
    return best;
}
} // namespace safedrive
