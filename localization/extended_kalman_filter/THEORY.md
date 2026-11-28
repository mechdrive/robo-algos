# Theory — Extended Kalman Filter (EKF) Localization

## 1. Nonlinear State & Measurement Models

Robot state: $\mathbf{x}_k = [x_k, y_k, \theta_k]^T$. Control input: $\mathbf{u}_k = [v_k, \omega_k]^T$.

### Motion Model $g(\mathbf{x}, \mathbf{u})$

$$
g(\mathbf{x}, \mathbf{u}) = \begin{bmatrix}
x + v \cos(\theta)\,\Delta t \\
y + v \sin(\theta)\,\Delta t \\
\operatorname{wrap}(\theta + \omega\,\Delta t)
\end{bmatrix}
$$

### Motion Jacobian $G_k = \frac{\partial g}{\partial \mathbf{x}}$

$$
G_k = \begin{bmatrix}
1 & 0 & -v \sin(\theta)\,\Delta t \\
0 & 1 & \;\;v \cos(\theta)\,\Delta t \\
0 & 0 & 1
\end{bmatrix}
$$

### Range-Bearing Measurement Model $h(\mathbf{x}, \mathbf{m}_i)$

For known landmark $\mathbf{m}_i = [m_x, m_y]^T$, let $\delta_x = m_x - x$, $\delta_y = m_y - y$, $q = \delta_x^2 + \delta_y^2$, $r = \sqrt{q}$:

$$
h(\mathbf{x}, \mathbf{m}_i) = \begin{bmatrix}
r \\
\operatorname{wrap}(\operatorname{atan2}(\delta_y, \delta_x) - \theta)
\end{bmatrix}
$$

### Measurement Jacobian $H_k = \frac{\partial h}{\partial \mathbf{x}}$

$$
H_k = \begin{bmatrix}
-\frac{\delta_x}{r} & -\frac{\delta_y}{r} & 0 \\
\frac{\delta_y}{q} & -\frac{\delta_x}{q} & -1
\end{bmatrix}
$$

Notice the innovation bearing $\phi_{\text{meas}} - \phi_{\text{pred}}$ must always be wrapped to $[-\pi, \pi]$.

## 2. Complexity

- **Time:** $O(n^3 + m)$ for state dimension $n=3$ and $m$ visible landmarks ($O(1)$ per landmark update).
- **Space:** $O(n^2)$ ($3\times 3$ covariance).

## 3. References

- Thrun, Burgard, Fox, *Probabilistic Robotics*, Ch. 3 & Ch. 7.
