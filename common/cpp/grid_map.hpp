#pragma once
/// @file grid_map.hpp
/// @brief Fixed-size embedded-friendly 2D occupancy grid map.

#include <array>
#include <cmath>
#include <cstdint>

namespace rfs {

struct GridCell {
    int x = 0;
    int y = 0;
    bool operator==(const GridCell& other) const {
        return x == other.x && y == other.y;
    }
    bool operator!=(const GridCell& other) const {
        return !(*this == other);
    }
};

/// Fixed-capacity occupancy grid map (0 = free, 1 = occupied).
/// Uses zero dynamic memory allocation so it can run on microcontrollers.
template <int MaxW, int MaxH>
class GridMap {
public:
    explicit GridMap(int width = MaxW, int height = MaxH, double resolution = 1.0)
        : width_(width <= MaxW ? width : MaxW),
          height_(height <= MaxH ? height : MaxH),
          resolution_(resolution > 0.0 ? resolution : 1.0) {
        clear();
    }

    void clear() {
        for (auto& row : cells_) {
            row.fill(0);
        }
    }

    int width() const { return width_; }
    int height() const { return height_; }
    double resolution() const { return resolution_; }

    bool in_bounds(int gx, int gy) const {
        return gx >= 0 && gx < width_ && gy >= 0 && gy < height_;
    }

    bool is_free(int gx, int gy) const {
        return in_bounds(gx, gy) && cells_[static_cast<size_t>(gy)][static_cast<size_t>(gx)] == 0;
    }

    void set_obstacle(int gx, int gy) {
        if (in_bounds(gx, gy)) {
            cells_[static_cast<size_t>(gy)][static_cast<size_t>(gx)] = 1;
        }
    }

    void add_rect_obstacle(int x_min, int y_min, int x_max, int y_max) {
        for (int gx = x_min; gx <= x_max; ++gx) {
            for (int gy = y_min; gy <= y_max; ++gy) {
                set_obstacle(gx, gy);
            }
        }
    }

private:
    int width_;
    int height_;
    double resolution_;
    std::array<std::array<std::uint8_t, MaxW>, MaxH> cells_{};
};

}  // namespace rfs
