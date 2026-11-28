#pragma once
/// @file dijkstra.hpp
/// @brief Embedded-friendly Dijkstra grid planner (no heap allocation in core search).

#include "grid_map.hpp"

#include <array>
#include <cmath>
#include <limits>

namespace rfs::planning {

struct PathResult {
    static constexpr int MAX_PATH_LEN = 1024;
    std::array<GridCell, MAX_PATH_LEN> cells{};
    int length = 0;
    double cost = std::numeric_limits<double>::infinity();
    int explored_count = 0;
    bool found = false;
};

namespace detail {

template <int MaxCells>
struct FixedMinHeap {
    struct Node {
        double cost;
        int idx;
    };
    std::array<Node, MaxCells * 4> data{};
    int size = 0;

    void push(double cost, int idx) {
        if (size >= static_cast<int>(data.size())) return;
        int i = size++;
        data[static_cast<size_t>(i)] = {cost, idx};
        while (i > 0) {
            int p = (i - 1) / 2;
            if (data[static_cast<size_t>(p)].cost <= data[static_cast<size_t>(i)].cost) break;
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
            if (l < size && data[static_cast<size_t>(l)].cost < data[static_cast<size_t>(smallest)].cost)
                smallest = l;
            if (r < size && data[static_cast<size_t>(r)].cost < data[static_cast<size_t>(smallest)].cost)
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

}  // namespace detail

/// Run Dijkstra shortest-path search on a fixed-size GridMap.
template <int MaxW, int MaxH>
PathResult dijkstra(const GridMap<MaxW, MaxH>& grid,
                    GridCell start,
                    GridCell goal,
                    bool allow_diagonal = true) {
    PathResult result;
    if (!grid.is_free(start.x, start.y) || !grid.is_free(goal.x, goal.y)) {
        return result;
    }

    constexpr int MaxCells = MaxW * MaxH;
    const int w = grid.width();
    const auto to_idx = [w](int x, int y) { return y * w + x; };

    std::array<double, MaxCells> dist{};
    dist.fill(std::numeric_limits<double>::infinity());
    std::array<int, MaxCells> parent{};
    parent.fill(-1);
    std::array<bool, MaxCells> closed{};
    closed.fill(false);

    detail::FixedMinHeap<MaxCells> pq;
    const int start_idx = to_idx(start.x, start.y);
    const int goal_idx = to_idx(goal.x, goal.y);
    dist[static_cast<size_t>(start_idx)] = 0.0;
    pq.push(0.0, start_idx);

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
            result.cost = cur.cost;
            std::array<GridCell, PathResult::MAX_PATH_LEN> rev{};
            int len = 0;
            int trace = goal_idx;
            while (trace != -1 && len < PathResult::MAX_PATH_LEN) {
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
            const double new_cost = cur.cost + step_mult[static_cast<size_t>(d)] * grid.resolution();
            if (new_cost < dist[static_cast<size_t>(nidx)]) {
                dist[static_cast<size_t>(nidx)] = new_cost;
                parent[static_cast<size_t>(nidx)] = cur.idx;
                pq.push(new_cost, nidx);
            }
        }
    }

    return result;
}

}  // namespace rfs::planning
