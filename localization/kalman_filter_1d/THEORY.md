# Theory — 1D Kalman Filter

## 1. Problem Statement

Estimate an unknown scalar state $x_k \in \mathbb{R}$ at discrete time step $k$ given linear Gaussian motion and measurement models:

$$x_k = a x_{k-1} + b u_k + w_k, \qquad w_k \sim \mathcal{N}(0, Q)$$
$$z_k = c x_k + v_k, \qquad v_k \sim \mathcal{N}(0, R)$$

## 2. Predict and Update Equations

### Predict Step
$$\hat{x}_{k|k-1} = a \hat{x}_{k-1|k-1} + b u_k$$
$$P_{k|k-1} = a^2 P_{k-1|k-1} + Q$$

### Update (Correction) Step
- Innovation: $y_k = z_k - c \hat{x}_{k|k-1}$
- Innovation variance: $S_k = c^2 P_{k|k-1} + R$
- Kalman gain:

$$K_k = \frac{P_{k|k-1} c}{c^2 P_{k|k-1} + R}$$

- State and variance update:

$$\hat{x}_{k|k} = \hat{x}_{k|k-1} + K_k y_k$$
$$P_{k|k} = (1 - K_k c) P_{k|k-1}$$

Notice $K_k \in [0, 1/c]$ balances trust between prediction ($Q$) and measurement ($R$): as $R \to 0$, $K_k \to 1/c$ (trust measurement); as $P_{k|k-1} \to 0$, $K_k \to 0$ (trust model).

## 3. Complexity

- **Time:** $O(1)$ per step.
- **Space:** $O(1)$ (just $\hat{x}$ and $P$ — ideal for microcontrollers).

## 4. References

- Thrun, Burgard, Fox, *Probabilistic Robotics*, Ch. 3.
- R. E. Kalman, "A New Approach to Linear Filtering and Prediction Problems," *ASME Journal of Basic Engineering*, 1960.
