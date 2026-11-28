#pragma once
/// @file astar.hpp
/// @brief Embedded-friendly A* grid planner (no heap allocations in core loop).

#include "grid_map.hpp"

#include <array>
#include <cmath>
#include <limits>

namespace rfs::planning {

enum class Heuristic { Euclidean, Manhattan };

struct AStarResult {
    static constexpr int MAX_PATH_LEN = 1024;
    std::array<GridCell, MAX_PATH_LEN> cells{};
    int length = 0;
    double cost = std::numeric_limits<double>::infinity();
    int explored_count = 0;
    bool found = false;
};

namespace astar_detail {

template <int MaxCells>
struct FixedFHeap {
    struct Node {
        double f;
        double g;
        int idx;
    };
    std::array<Node, MaxCells * 4> data{};
    int size = 0;

    void push(double f, double g, int idx) {
        if (size >= static_cast<int>(data.size())) return;
        int i = size++;
        data[static_cast<size_t>(i)] = {f, g, idx};
        while (i > 0) {
            int p = (i - 1) / 2;
            if (data[static_cast<size_t>(p)].f <= data[static_cast<size_t>(i)].f) break;
            Node tmp = data[static_cast<size_t>(p)];
            data[static_cast<size_t>(p)] = data[static_cast<size_t>(i)];
            data[static_cast<size_t>(i)] = tmp;
            i = p;
        }
    }

    Node pop() {
        Node top = data[0];
        data[0] = data[static_cast<size_t>(--size)];
        int i = 0;
        while (true) {
            int l = 2 * i + 1;
            int r = 2 * i + 2;
            int smallest = i;
            if (l < size && data[static_cast<size_t>(l)].f < data[static_cast<size_t>(smallest)].f)
                smallest = l;
            if (r < size && data[static_cast<size_t>(r)].f < data[static_cast<size_t>(smallest)].f)
                smallest = r;
            if (smallest == i) break;
            Node tmp = data[static_cast<size_t>(i)];
            data[static_cast<size_t>(i)] = data[static_cast<size_t>(smallest)];
            data[static_cast<size_t>(smallest)] = tmp;
            i = smallest;
        }
        return top;
    }

    bool empty() const { return size == 0; }
};

inline double compute_heuristic(int ax, int ay, int bx, int by, double res, Heuristic h) {
    const double dx = static_cast<double>(std::abs(bx - ax));
    const double dy = static_cast<double>(std::abs(by - ay));
    if (h == Heuristic::Manhattan) {
        return res * (dx + dy);
    }
    return res * std::hypot(dx, dy);
}

}  // namespace astar_detail

/// Run A* search on a fixed-size GridMap.
template <int MaxW, int MaxH>
AStarResult astar(const GridMap<MaxW, MaxH>& grid,
                  GridCell start,
                  GridCell goal,
                  Heuristic heuristic = Heuristic::Euclidean,
                  bool allow_diagonal = true) {
    AStarResult result;
    if (!grid.is_free(start.x, start.y) || !grid.is_free(goal.x, goal.y)) {
        return result;
    }

    constexpr int MaxCells = MaxW * MaxH;
    const int w = grid.width();
    const auto to_idx = [w](int x, int y) { return y * w + x; };

    std::array<double, MaxCells> g_score{};
    g_score.fill(std::numeric_limits<double>::infinity());
    std::array<int, MaxCells> parent{};
    parent.fill(-1);
    std::array<bool, MaxCells> closed{};
    closed.fill(false);

    astar_detail::FixedFHeap<MaxCells> pq;
    const int start_idx = to_idx(start.x, start.y);
    const int goal_idx = to_idx(goal.x, goal.y);
    const double h0 = astar_detail::compute_heuristic(
        start.x, start.y, goal.x, goal.y, grid.resolution(), heuristic);
    g_score[static_cast<size_t>(start_idx)] = 0.0;
    pq.push(h0, 0.0, start_idx);

    constexpr std::array<int, 8> dx{1, -1, 0, 0, 1, 1, -1, -1};
    constexpr std::array<int, 8> dy{0, 0, 1, -1, 1, -1, 1, -1};
    const double diag = std::sqrt(2.0);
    const std::array<double, 8> step_mult{1.0, 1.0, 1.0, 1.0, diag, diag, diag, diag};
    const int num_dirs = allow_diagonal ? 8 : 4;

    while (!pq.empty()) {
        const auto cur = pq.pop();
        if (closed[static_cast<size_t>(cur.idx)]) continue;
        closed[static_cast<size_t>(cur.idx)] = true;
        result.explored_count++;

        if (cur.idx == goal_idx) {
            result.found = true;
            result.cost = cur.g;
            std::array<GridCell, AStarResult::MAX_PATH_LEN> rev{};
            int len = 0;
            int trace = goal_idx;
            while (trace != -1 && len < AStarResult::MAX_PATH_LEN) {
                rev[static_cast<size_t>(len++)] = {trace % w, trace / w};
                if (trace == start_idx) break;
                trace = parent[static_cast<size_t>(trace)];
            }
            result.length = len;
            for (int i = 0; i < len; ++i) {
                result.cells[static_cast<size_t>(i)] = rev[static_cast<size_t>(len - 1 - i)];
            }
            return result;
        }

        const int cx = cur.idx % w;
        const int cy = cur.idx / w;
        for (int d = 0; d < num_dirs; ++d) {
            const int nx = cx + dx[static_cast<size_t>(d)];
            const int ny = cy + dy[static_cast<size_t>(d)];
            if (!grid.is_free(nx, ny)) continue;
            if (d >= 4) {
                if (!grid.is_free(cx + dx[static_cast<size_t>(d)], cy) ||
                    !grid.is_free(cx, cy + dy[static_cast<size_t>(d)])) {
                    continue;
                }
            }
            const int nidx = to_idx(nx, ny);
            if (closed[static_cast<size_t>(nidx)]) continue;
            const double tentative_g = cur.g + step_mult[static_cast<size_t>(d)] * grid.resolution();
            if (tentative_g < g_score[static_cast<size_t>(nidx)]) {
                g_score[static_cast<size_t>(nidx)] = tentative_g;
                parent[static_cast<size_t>(nidx)] = cur.idx;
                const double f = tentative_g + astar_detail::compute_heuristic(
                    nx, ny, goal.x, goal.y, grid.resolution(), heuristic);
                pq.push(f, tentative_g, nidx);
            }
        }
    }

    return result;
}

}  // namespace rfs::planning
