# Theory — A* Search Algorithm

## 1. Problem Statement

Given a weighted graph $G = (V, E)$ with non-negative edge costs, start $s$, and goal $g$, find a minimum-cost path from $s$ to $g$ while minimizing unnecessary node expansions.

## 2. Evaluation Function

A\* prioritizes vertices by:

$$f(n) = g(n) + h(n)$$

- $g(n)$: exact cost-to-come from $s$ to $n$.
- $h(n)$: heuristic estimate of cost-to-go from $n$ to $g$.

## 3. Admissibility and Consistency

- **Admissible:** $0 \le h(n) \le h^*(n)$ for all $n$, where $h^*(n)$ is the true shortest distance to $g$. Admissibility guarantees that the first time $g$ is popped from the open set, $g(\text{goal})$ is optimal.
- **Consistent (Monotone):** $h(u) \le w(u, v) + h(v)$ for every edge $(u, v)$. Consistency guarantees that every popped node already has its final optimal $g(u)$, so nodes never need to be re-opened.

### Heuristics on a Grid of Resolution $r$

1. **Euclidean:** $h_E(n) = r\sqrt{(x_n - x_g)^2 + (y_n - y_g)^2}$. Admissible and consistent on both 4- and 8-connected grids.
2. **Manhattan:** $h_M(n) = r(|x_n - x_g| + |y_n - y_g|)$. Admissible on 4-connected grids; **inadmissible** on 8-connected grids where diagonal steps cost $r\sqrt{2} < 2r$.

## 4. Complexity

- **Time:** $O(E \log V)$ worst case, often orders of magnitude faster than Dijkstra in practice.
- **Space:** $O(V)$ for $g$-scores, parent pointers, and closed flags.

## 5. References

- Hart, Nilsson, Raphael, "A Formal Basis for the Heuristic Determination of Minimum Cost Paths," *IEEE Trans. Systems Science and Cybernetics*, 1968.
- Steven M. LaValle, *Planning Algorithms*, Ch. 2.
