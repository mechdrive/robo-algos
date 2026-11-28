# Theory — Particle Filter Localization

## 1. Non-Parametric Belief Representation

Approximate posterior $p(\mathbf{x}_k \mid \mathbf{z}_{1:k}, \mathbf{u}_{1:k})$ using $N$ weighted particles $\{(\mathbf{x}_k^{(i)}, w_k^{(i)})\}_{i=1}^N$:

1. **Motion Sampling:** Propagate each particle with control noise:
   $$\mathbf{x}_k^{(i)} \sim p(\mathbf{x}_k \mid \mathbf{x}_{k-1}^{(i)}, \mathbf{u}_k)$$
2. **Importance Weighting:** Score each particle against range measurements to known landmarks $\mathbf{m}_j$:
   $$\log w_k^{(i)} = -\frac{1}{2\sigma_r^2}\sum_j \left(z_{k,j} - \|\mathbf{m}_j - \mathbf{p}_k^{(i)}\|_2\right)^2$$
   Normalize $w_k^{(i)} \leftarrow \frac{w_k^{(i)}}{\sum_m w_k^{(m)}}$ using log-sum-exp for numerical stability.
3. **Low-Variance Systematic Resampling:** When $N_{\text{eff}} = \frac{1}{\sum_i (w^{(i)})^2} < \frac{N}{2}$, draw $r \sim \mathcal{U}(0, 1/N)$ and step through cumulative weights at spacing $1/N$.

## 2. Complexity

- **Time:** $O(N \cdot M)$ per update ($N$ particles, $M$ landmarks); resampling is $O(N)$.
- **Space:** $O(N)$ fixed-size particle buffer.

## 3. References

- Thrun, Burgard, Fox, *Probabilistic Robotics*, Ch. 4 & Ch. 8.
