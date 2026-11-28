# Theory — Standard Denavit–Hartenberg Parameters

## 1. Standard DH Parameters per Joint $i$

| Symbol | Name | Meaning |
| :---: | :--- | :--- |
| $a_i$ | Link length | Distance along $x_i$ from $z_{i-1}$ to $z_i$ |
| $\alpha_i$ | Link twist | Angle about $x_i$ from $z_{i-1}$ to $z_i$ |
| $d_i$ | Link offset | Distance along $z_{i-1}$ from $x_{i-1}$ to $x_i$ |
| $\theta_i$ | Joint angle | Angle about $z_{i-1}$ from $x_{i-1}$ to $x_i$ |

## 2. Homogeneous Link Transform $A_i$

$$A_i = \operatorname{Rot}_z(\theta_i)\,\operatorname{Trans}_z(d_i)\,\operatorname{Trans}_x(a_i)\,\operatorname{Rot}_x(\alpha_i)$$

$$
A_i = \begin{bmatrix}
\cos\theta_i & -\sin\theta_i\cos\alpha_i & \sin\theta_i\sin\alpha_i & a_i\cos\theta_i \\
\sin\theta_i & \cos\theta_i\cos\alpha_i  & -\cos\theta_i\sin\alpha_i & a_i\sin\theta_i \\
0            & \sin\alpha_i              & \cos\alpha_i              & d_i \\
0            & 0                         & 0                         & 1
\end{bmatrix}
$$

## 3. Forward Kinematics Chain

$$T_{0n}(q) = \prod_{i=1}^{n} A_i(a_i, \alpha_i, d_i, \theta_i)$$

## 4. Complexity

- **Time:** $O(n)$ $4\times 4$ matrix multiplications for an $n$-DOF arm.
- **Space:** $O(n)$ joint frames (fixed-size `std::array` in C++).

## 5. References

- John J. Craig, *Introduction to Robotics: Mechanics and Control*, Ch. 3.
- Lynch & Park, *Modern Robotics*, Ch. 4.
