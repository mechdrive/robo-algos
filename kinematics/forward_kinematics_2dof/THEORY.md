# Theory — Forward Kinematics of a 2-DOF Planar Arm

## 1. Problem Statement

Given a planar robot arm with two revolute joints, compute the position of the end-effector in the world frame as a function of the joint angles $q_1$ and $q_2$ and the link lengths $L_1$ and $L_2$.

## 2. Coordinate Frames

We attach a coordinate frame to each link:

| Frame   | Origin          | Description                           |
|---------|-----------------|---------------------------------------|
| $\{0\}$ | Base $(0,0)$   | World / base frame                    |
| $\{1\}$ | Joint 1         | Attached to end of link 1             |
| $\{E\}$ | End-effector    | Attached to end of link 2             |

## 3. Homogeneous Transformation Matrices

### 3.1 Frame $\{0\}$ → Frame $\{1\}$

A rotation by $q_1$ about the $z$-axis followed by a translation of $L_1$ along the local $x$-axis:

$$
T_{01}(q_1) =
\begin{bmatrix}
\cos q_1 & -\sin q_1 & L_1 \cos q_1 \\
\sin q_1 &  \cos q_1 & L_1 \sin q_1 \\
0        &  0        & 1
\end{bmatrix}
$$

### 3.2 Frame $\{1\}$ → Frame $\{E\}$

A rotation by $q_2$ about the $z$-axis followed by a translation of $L_2$ along the local $x$-axis:

$$
T_{1E}(q_2) =
\begin{bmatrix}
\cos q_2 & -\sin q_2 & L_2 \cos q_2 \\
\sin q_2 &  \cos q_2 & L_2 \sin q_2 \\
0        &  0        & 1
\end{bmatrix}
$$

### 3.3 Full Forward Kinematics

The end-effector pose in the base frame is:

$$
T_{0E} = T_{01}(q_1) \cdot T_{1E}(q_2)
$$

Carrying out the multiplication:

$$
T_{0E} =
\begin{bmatrix}
\cos(q_1+q_2) & -\sin(q_1+q_2) & L_1 \cos q_1 + L_2 \cos(q_1+q_2) \\
\sin(q_1+q_2) &  \cos(q_1+q_2) & L_1 \sin q_1 + L_2 \sin(q_1+q_2) \\
0             &  0              & 1
\end{bmatrix}
$$

## 4. Extracting the End-Effector Position

From the last column of $T_{0E}$:

$$
\boxed{
\begin{aligned}
x_E &= L_1 \cos q_1 + L_2 \cos(q_1 + q_2) \\
y_E &= L_1 \sin q_1 + L_2 \sin(q_1 + q_2)
\end{aligned}
}
$$

The intermediate joint position (end of link 1) is simply:

$$
x_1 = L_1 \cos q_1, \qquad y_1 = L_1 \sin q_1
$$

## 5. Jacobian (Velocity Kinematics)

The **Jacobian** $J$ relates joint velocities $\dot{q}$ to the end-effector velocity $\dot{p}$:

$$
\dot{p} = J(q)\,\dot{q}
$$

For this arm:

$$
J =
\begin{bmatrix}
\dfrac{\partial x_E}{\partial q_1} & \dfrac{\partial x_E}{\partial q_2} \\[8pt]
\dfrac{\partial y_E}{\partial q_1} & \dfrac{\partial y_E}{\partial q_2}
\end{bmatrix}
=
\begin{bmatrix}
-L_1 \sin q_1 - L_2 \sin(q_1+q_2) & -L_2 \sin(q_1+q_2) \\
 L_1 \cos q_1 + L_2 \cos(q_1+q_2) &  L_2 \cos(q_1+q_2)
\end{bmatrix}
$$

**Singularity** occurs when $\det(J) = 0$:

$$
\det(J) = L_1 L_2 \sin q_2 = 0 \implies q_2 = 0 \text{ or } \pi
$$

At a singularity the arm is fully extended or folded back, and the end-effector loses the ability to move in the radial direction.

## 6. Workspace Analysis

The reachable workspace is an annular region (ring) in the plane:

$$
|L_1 - L_2| \leq r \leq L_1 + L_2
$$

where $r = \sqrt{x_E^2 + y_E^2}$.

- **Outer boundary** ($r = L_1 + L_2$): arm fully stretched ($q_2 = 0$).
- **Inner boundary** ($r = |L_1 - L_2|$): arm fully folded ($q_2 = \pi$).
- When $L_1 = L_2$ the inner boundary collapses to the origin, meaning the end-effector can reach $(0, 0)$.

## 7. Denavit–Hartenberg Parameters

The DH parameters for the 2-DOF planar arm (using the standard convention) are:

| Link $i$ | $a_i$ | $\alpha_i$ | $d_i$ | $\theta_i$ |
|-----------|--------|------------|--------|------------|
| 1         | $L_1$  | $0$        | $0$    | $q_1$      |
| 2         | $L_2$  | $0$        | $0$    | $q_2$      |

Since the arm is planar, $\alpha_i = 0$ and $d_i = 0$ for every link.
