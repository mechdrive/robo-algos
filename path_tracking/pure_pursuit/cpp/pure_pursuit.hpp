#pragma once
/// @file pure_pursuit.hpp
/// @brief Embedded-friendly Pure Pursuit geometric path-tracking controller.

#include "math_utils.hpp"

#include <cmath>

namespace rfs::tracking {

struct Waypoint2D {
    double x = 0.0;
    double y = 0.0;
};

class PurePursuitController {
public:
    PurePursuitController(double wheelbase = 2.0,
                          double lookahead_base = 1.5,
                          double lookahead_gain = 0.3,
                          double max_steer = rfs::deg2rad(35.0));

    double compute_steering(double x,
                            double y,
                            double theta,
                            double v,
                            const Waypoint2D* path,
                            int num_points,
                            int& in_out_min_idx) const;

    double wheelbase() const { return wheelbase_; }

private:
    double wheelbase_;
    double lookahead_base_;
    double lookahead_gain_;
    double max_steer_;
};

}  // namespace rfs::tracking
