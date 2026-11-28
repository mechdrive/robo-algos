# Theory — 6-DOF Geometric Jacobian & Damped Least Squares IK

## 1. Geometric Jacobian

For revolute joint $i$ ($i = 1, \dots, 6$), let $\mathbf{p}_{i-1}$ be the origin and $\mathbf{z}_{i-1}$ the $z$-axis of frame $\{i-1\}$ in the base frame $\{0\}$. The $i$-th column of $J(q) \in \mathbb{R}^{6\times 6}$ is:

$$
J_i = \begin{bmatrix}
\mathbf{z}_{i-1} \times (\mathbf{p}_e - \mathbf{p}_{i-1}) \\
\mathbf{z}_{i-1}
\end{bmatrix}
$$

## 2. 6-DOF Pose Error

Given desired pose $T_d = (R_d, \mathbf{p}_d)$ and current pose $T_e = (R_e, \mathbf{p}_e)$:
- Position error: $\mathbf{e}_p = \mathbf{p}_d - \mathbf{p}_e$.
- Orientation error (vector part of rotation difference):

$$\mathbf{e}_o = \frac{1}{2}\left(\mathbf{n}_e \times \mathbf{n}_d + \mathbf{s}_e \times \mathbf{s}_d + \mathbf{a}_e \times \mathbf{a}_d\right)$$

## 3. Damped Least Squares (Levenberg–Marquardt)

Minimize $\|J\Delta q - \mathbf{e}\|_2^2 + \lambda^2 \|\Delta q\|_2^2$:

$$\Delta q = J^T (J J^T + \lambda^2 I_6)^{-1} \mathbf{e}$$

where $\lambda > 0$ bounds joint velocities near singularities ($\det J \to 0$).

## 4. References

- Siciliano et al., *Robotics: Modelling, Planning and Control*, Ch. 3.
- S. R. Buss, "Introduction to Inverse Kinematics with Jacobian Transpose, Pseudoinverse and Damped Least Squares methods," 2004.
