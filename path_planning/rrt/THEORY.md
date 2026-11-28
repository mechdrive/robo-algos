# Theory — Rapidly-exploring Random Tree (RRT)

## 1. Problem Statement

Given a continuous configuration space $\mathcal{C} \subset \mathbb{R}^d$, obstacle region $\mathcal{C}_{\text{obs}}$, start $q_{\text{start}}$, and goal $q_{\text{goal}}$, find a collision-free path $\sigma: [0, 1] \to \mathcal{C}_{\text{free}}$.

## 2. Algorithm Steps

1. **Sample:** Draw $q_{\text{rand}}$ uniformly from $\mathcal{C}$ (with probability $p_{\text{goal}}$, pick $q_{\text{goal}}$).
2. **Nearest:** Find $q_{\text{near}} = \arg\min_{v \in V} \|v - q_{\text{rand}}\|_2$.
3. **Steer:** Move from $q_{\text{near}}$ toward $q_{\text{rand}}$ by step size $\eta$:

$$q_{\text{new}} = q_{\text{near}} + \min\left(\eta, \|q_{\text{rand}} - q_{\text{near}}\|\right)\frac{q_{\text{rand}} - q_{\text{near}}}{\|q_{\text{rand}} - q_{\text{near}}\|}$$

4. **Collision Check:** Verify the segment $\overline{q_{\text{near}} q_{\text{new}}}$ does not intersect any obstacle.
5. **Extend:** Add $q_{\text{new}}$ and edge $(q_{\text{near}}, q_{\text{new}})$ to the tree. Stop if $\|q_{\text{new}} - q_{\text{goal}}\| \le r_{\text{goal}}$ and the final segment is collision-free.

## 3. Properties & Complexity

- **Probabilistically complete:** As iterations $N \to \infty$, probability of finding a feasible path approaches $1$.
- **Not asymptotically optimal:** RRT finds a *feasible* path, generally jagged and suboptimal (addressed by RRT\*).
- **Complexity:** Naive nearest-neighbor takes $O(N)$ per iteration ($O(N^2)$ total); with a $k$-d tree, $O(N \log N)$.

## 4. References

- S. M. LaValle, "Rapidly-exploring random trees: A new tool for path planning," Technical Report 98-11, 1998.
- S. M. LaValle, *Planning Algorithms*, Ch. 5.
