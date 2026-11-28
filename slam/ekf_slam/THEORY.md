# Theory — 2D EKF-SLAM

## 1. Augmented State & Covariance

With $N$ observed landmarks, state dimension is $3 + 2N$:

$$\boldsymbol{\mu} = \begin{bmatrix} \mathbf{x}_r \\ \mathbf{m}_1 \\ \vdots \\ \mathbf{m}_N \end{bmatrix}, \qquad \Sigma = \begin{bmatrix} \Sigma_{rr} & \Sigma_{rm} \\ \Sigma_{mr} & \Sigma_{mm} \end{bmatrix}$$

## 2. Prediction Step

Only the robot pose block $\mathbf{x}_r = [x, y, \theta]^T$ evolves under control $(v, \omega)$:

$$G_t = I + F_x^T \begin{bmatrix} 0 & 0 & -v\sin\theta\,\Delta t \\ 0 & 0 & v\cos\theta\,\Delta t \\ 0 & 0 & 0 \end{bmatrix} F_x, \qquad \Sigma_{t|t-1} = G_t \Sigma_{t-1} G_t^T + F_x^T Q F_x$$

where $F_x = [I_3 \;\; 0_{3\times 2N}]$.

## 3. Landmark Initialization & Measurement Update

When landmark $j$ is seen for the first time at range $r$ and bearing $\phi$:

$$m_{j,x} = x + r\cos(\theta + \phi), \qquad m_{j,y} = y + r\sin(\theta + \phi)$$

For subsequent observations of landmark $j$, let $\delta_x = m_{j,x} - x$, $\delta_y = m_{j,y} - y$, $q = \delta_x^2 + \delta_y^2$:

$$
H_{\text{low}} = \frac{1}{q} \begin{bmatrix}
-\sqrt{q}\,\delta_x & -\sqrt{q}\,\delta_y & 0 & \sqrt{q}\,\delta_x & \sqrt{q}\,\delta_y \\
\delta_y & -\delta_x & -q & -\delta_y & \delta_x
\end{bmatrix}
$$

mapped to full dimension $3+2N$ via $F_{x,j}$.

## 4. Complexity

- **Time:** $O(N^2)$ per landmark update (dense covariance update of $(3+2N)\times(3+2N)$ matrix).
- **Space:** $O(N^2)$ covariance matrix.

## 5. References

- Thrun, Burgard, Fox, *Probabilistic Robotics*, Ch. 10.
