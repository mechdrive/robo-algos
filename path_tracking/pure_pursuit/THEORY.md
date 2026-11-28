# Theory — Pure Pursuit Controller

## 1. Geometric Derivation

Let the rear axle be at $(x, y)$ with heading $\theta$ and wheelbase $L$. Let the target lookahead point $(x_L, y_L)$ be at distance $L_d$ with heading offset:

$$\alpha = \operatorname{wrap}\left(\operatorname{atan2}(y_L - y, x_L - x) - \theta\right)$$

Fitting a circular arc of radius $R$ tangent to the vehicle heading and passing through the lookahead point gives $L_d = 2 R \sin\alpha$, so the required curvature is:

$$\kappa = \frac{1}{R} = \frac{2\sin\alpha}{L_d}$$

From the kinematic bicycle relation $\tan\delta = L \kappa$:

$$\delta = \operatorname{atan2}\left(2 L \sin\alpha,\; L_d\right)$$

Usually $L_d = k_v v + L_{d,0}$ scales linearly with speed $v$, and steering is clamped to $[-\delta_{\max}, \delta_{\max}]$.

## 2. Complexity

- **Time:** $O(N)$ nearest/lookahead search along $N$ waypoints (or $O(1)$ amortized with monotonic index).
- **Space:** $O(1)$ controller state.

## 3. References

- R. Coulter, "Implementation of the Pure Pursuit Path Tracking Algorithm," CMU-RI-TR-92-01, 1992.
