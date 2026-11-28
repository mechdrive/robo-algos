# Theory — Dijkstra's Shortest Path Algorithm

## 1. Problem Statement

Given a weighted graph $G = (V, E)$ with non-negative edge weights $w(u, v) \ge 0$, a start vertex $s \in V$, and a goal vertex $g \in V$, find a path $P = (v_0, v_1, \dots, v_k)$ with $v_0 = s$, $v_k = g$ that minimizes total cost:

$$J(P) = \sum_{i=0}^{k-1} w(v_i, v_{i+1})$$

On a 2D occupancy grid with cell resolution $r$, cardinal steps cost $r$ and diagonal steps cost $r\sqrt{2}$.

## 2. Assumptions

1. All edge costs are strictly non-negative ($w(u, v) \ge 0$).
2. The occupancy grid is static during planning.
3. Diagonal moves are permitted only when both adjacent cardinal cells are free (no corner-cutting).

## 3. Mathematical Formulation & Optimality

Maintain a tentative cost-to-come $g(v)$ initialized to $g(s) = 0$ and $g(v) = \infty$ for $v \ne s$, plus a min-priority queue $Q$ ordered by $g(v)$.

At each step, pop $u = \arg\min_{v \in Q} g(v)$:
- Because all edge weights are non-negative, any remaining path through another unvisited vertex $v'$ has cost $g(v') + \dots \ge g(u)$. Thus $g(u)$ is **final and optimal** upon expansion.
- For each free neighbor $v$ of $u$, perform **edge relaxation**:

$$g_{\text{new}}(v) = g(u) + w(u, v)$$

If $g_{\text{new}}(v) < g(v)$, update $g(v) \leftarrow g_{\text{new}}(v)$ and $\text{parent}(v) \leftarrow u$.

## 4. Pseudocode

```text
function DIJKSTRA(grid, start, goal):
    g[start] <- 0, all other g <- inf
    push (0, start) to min-heap Q
    while Q is not empty:
        (cost, u) <- pop_min(Q)
        if u == goal: return reconstruct_path(parent, start, goal)
        if u in closed: continue
        add u to closed
        for (v, step_cost) in neighbors(grid, u):
            if g[u] + step_cost < g[v]:
                g[v] <- g[u] + step_cost
                parent[v] <- u
                push (g[v], v) to Q
    return NO_PATH
```

## 5. Complexity

Let $V = W \times H$ be the number of grid cells and $E \le 8V$ the number of edges:
- **Time complexity:** $O((V + E)\log V) = O(V \log V)$ with a binary heap.
- **Space complexity:** $O(V)$ for cost, parent, and closed arrays.

## 6. Limitations

- Explores uniformly in all directions (no goal heuristic), expanding many unnecessary nodes compared to A*.
- Fails to guarantee optimality if negative edge weights exist (Bellman-Ford handles those).

## 7. References

- Steven M. LaValle, *Planning Algorithms*, Ch. 2.
- E. W. Dijkstra, "A note on two problems in connexion with graphs," *Numerische Mathematik*, 1959.
