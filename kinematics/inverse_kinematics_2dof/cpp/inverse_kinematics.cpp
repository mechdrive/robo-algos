/// @file inverse_kinematics.cpp
/// @brief Implementation of analytical 2-DOF planar IK.

#include "inverse_kinematics.hpp"

#include <algorithm>
#include <cmath>
#include <sstream>
#include <stdexcept>

namespace rfs {
namespace kinematics {

IKSolution inverse_kinematics(double x, double y, double L1, double L2) {
    // Validate link lengths
    if (L1 <= 0.0 || L2 <= 0.0) {
        std::ostringstream oss;
        oss << "Link lengths must be positive, got L1=" << L1
            << ", L2=" << L2;
        throw std::invalid_argument(oss.str());
    }

    const double r_sq = x * x + y * y;
    const double r    = std::sqrt(r_sq);

    constexpr double eps = 1e-9;

    // Reachability check
    if (r < std::abs(L1 - L2) - eps || r > L1 + L2 + eps) {
        std::ostringstream oss;
        oss << "Target (" << x << ", " << y << ") is unreachable. "
            << "Distance " << r << " not in ["
            << std::abs(L1 - L2) << ", " << (L1 + L2) << "]";
        throw std::domain_error(oss.str());
    }

    // cos(q2)
    double cos_q2 = (r_sq - L1 * L1 - L2 * L2) / (2.0 * L1 * L2);
    cos_q2 = std::clamp(cos_q2, -1.0, 1.0); // numerical safety

    const double sin_q2 = std::sqrt(1.0 - cos_q2 * cos_q2);

    IKSolution sol;
    sol.reachable = true;

    // Elbow-up  (sin_q2 > 0)
    sol.elbow_up.q2 = std::atan2(sin_q2, cos_q2);
    sol.elbow_up.q1 = std::atan2(y, x) -
                      std::atan2(L2 * sin_q2, L1 + L2 * cos_q2);

    // Elbow-down (sin_q2 < 0)
    sol.elbow_down.q2 = std::atan2(-sin_q2, cos_q2);
    sol.elbow_down.q1 = std::atan2(y, x) -
                        std::atan2(L2 * (-sin_q2), L1 + L2 * cos_q2);

    return sol;
}

} // namespace kinematics
} // namespace rfs
