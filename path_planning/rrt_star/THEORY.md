# Theory — RRT* (Asymptotically Optimal RRT)

## 1. Problem Statement

Standard RRT finds *a* feasible path, not the shortest path. RRT\* converges almost surely to the globally optimal collision-free path cost $c^*$ as the number of samples $n \to \infty$.

## 2. Neighborhood Radius

In a $d$-dimensional space, the connection/rewiring radius shrinks slowly as the tree grows:

$$r_n = \min\left(\gamma \left(\frac{\log n}{n}\right)^{1/d},\; \eta\right)$$

where $\eta$ is the maximum steering step size and $\gamma$ depends on the free-space volume.

## 3. Two Key Additions Over RRT

1. **Choose Best Parent:**
   Among collision-free neighbors $q_{\text{near}} \in \mathcal{N}(q_{\text{new}}, r_n)$, pick:

   $$q_{\text{min}} = \arg\min_{q \in \mathcal{N}} \left(\text{cost}(q) + \|q_{\text{new}} - q\|_2\right)$$

2. **Rewire Neighbors:**
   For every $q \in \mathcal{N} \setminus \{q_{\text{min}}\}$, if:

   $$\text{cost}(q_{\text{new}}) + \|q - q_{\text{new}}\|_2 < \text{cost}(q)$$

   and the segment $\overline{q_{\text{new}} q}$ is collision-free, set $\text{parent}(q) \leftarrow q_{\text{new}}$ and propagate the cost reduction to $q$'s descendants.

## 4. Complexity

- **Time:** $O(n \log n)$ with spatial indexing ($O(n^2)$ with linear neighbor scan).
- **Space:** $O(n)$ tree storage.

## 5. References

- S. Karaman and E. Frazzoli, "Sampling-based Algorithms for Optimal Motion Planning," *IJRR*, 2011.
- S. M. LaValle, *Planning Algorithms*, Ch. 5.
