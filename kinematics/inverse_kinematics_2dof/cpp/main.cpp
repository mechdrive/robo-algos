/// @file main.cpp
/// @brief Demo program for 2-DOF planar inverse kinematics.

#include "inverse_kinematics.hpp"

#include <cmath>
#include <cstdio>
#include <vector>

using namespace rfs::kinematics;

static constexpr double PI = 3.14159265358979323846;

int main() {
    const double L1 = 1.0;
    const double L2 = 0.8;

    // Test targets: a selection of points inside, on the boundary, and outside
    struct Target {
        double x, y;
        const char* label;
    };

    std::vector<Target> targets = {
        { 1.2,  0.6,  "Interior point"       },
        { 0.0,  1.0,  "On y-axis"            },
        {-0.5,  0.8,  "Second quadrant"      },
        { 1.8,  0.0,  "Outer boundary"       },
        { 0.2,  0.0,  "Inner boundary"       },
    };

    for (const auto& t : targets) {
        std::printf("─────────────────────────────────────\n");
        std::printf("Target: (%+.4f, %+.4f)  [%s]\n", t.x, t.y, t.label);
        std::printf("Reachable: %s\n",
                    is_reachable(t.x, t.y, L1, L2) ? "yes" : "no");

        try {
            IKSolution sol = inverse_kinematics(t.x, t.y, L1, L2);

            auto print_sol = [&](const char* name, const JointAngles& ja) {
                auto [fx, fy] = forward_kinematics(ja.q1, ja.q2, L1, L2);
                std::printf("  %-11s  q1=%+8.3f°  q2=%+8.3f°  "
                            "FK=(%+.4f, %+.4f)\n",
                            name,
                            ja.q1 * 180.0 / PI,
                            ja.q2 * 180.0 / PI,
                            fx, fy);
            };

            print_sol("Elbow-up:", sol.elbow_up);
            print_sol("Elbow-down:", sol.elbow_down);

        } catch (const std::exception& e) {
            std::printf("  Error: %s\n", e.what());
        }
    }

    // Also try an unreachable point
    std::printf("─────────────────────────────────────\n");
    std::printf("Target: (3.0, 0.0)  [Unreachable]\n");
    try {
        inverse_kinematics(3.0, 0.0, L1, L2);
    } catch (const std::domain_error& e) {
        std::printf("  Caught: %s\n", e.what());
    }

    return 0;
}
