#pragma once
/// @file stanley.hpp
/// @brief Embedded-friendly front-axle Stanley path-tracking controller.

#include "math_utils.hpp"

namespace rfs::tracking {

struct StanleyWaypoint {
    double x = 0.0;
    double y = 0.0;
    double yaw = 0.0;
};

class StanleyController {
public:
    StanleyController(double wheelbase = 2.0,
                      double k_gain = 1.6,
                      double k_soft = 0.5,
                      double max_steer = rfs::deg2rad(35.0));

    double compute_steering(double x,
                            double y,
                            double theta,
                            double v,
                            const StanleyWaypoint* path,
                            int num_points,
                            int& in_out_min_idx,
                            double* out_abs_cte = nullptr) const;

    double wheelbase() const { return wheelbase_; }

private:
    double wheelbase_;
    double k_gain_;
    double k_soft_;
    double max_steer_;
};

}  // namespace rfs::tracking
