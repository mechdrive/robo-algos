# Theory — 2D Constant-Velocity Kalman Filter

## 1. State-Space Model

State vector: $\mathbf{x}_k = [x_k, y_k, v_{x,k}, v_{y,k}]^T$.

$$
F = \begin{bmatrix}
1 & 0 & \Delta t & 0 \\
0 & 1 & 0 & \Delta t \\
0 & 0 & 1 & 0 \\
0 & 0 & 0 & 1
\end{bmatrix}, \qquad
H = \begin{bmatrix}
1 & 0 & 0 & 0 \\
0 & 1 & 0 & 0
\end{bmatrix}
$$

## 2. Predict & Update Equations

- **Predict:** $\hat{\mathbf{x}}_{k|k-1} = F\hat{\mathbf{x}}_{k-1|k-1}$, $P_{k|k-1} = F P_{k-1|k-1} F^T + Q$.
- **Innovation & Gain:** $\mathbf{y}_k = \mathbf{z}_k - H\hat{\mathbf{x}}_{k|k-1}$, $S_k = H P_{k|k-1} H^T + R$, $K_k = P_{k|k-1} H^T S_k^{-1}$.
- **Joseph-form Covariance Update (numerically guarantees symmetry & positive semi-definiteness):**

$$P_{k|k} = (I - K_k H) P_{k|k-1} (I - K_k H)^T + K_k R K_k^T$$

## 3. Complexity

Fixed $4\times 4$ and $2\times 2$ matrix operations: $O(1)$ per step, stack-allocated in C++17 via Eigen fixed-size matrices.

## 4. References

- Thrun, Burgard, Fox, *Probabilistic Robotics*, Ch. 3.
- Bar-Shalom et al., *Estimation with Applications to Tracking and Navigation*.
