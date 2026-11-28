# Theory — 2D Rotation Matrices and Homogeneous Transforms

## 1. The 2D Rotation Matrix

A point $\mathbf{p} = (x, y)^T$ can be rotated counter-clockwise by an angle
$\theta$ about the origin using the **rotation matrix**:

$$
R(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}
$$

so that the rotated point is $\mathbf{p}' = R(\theta)\,\mathbf{p}$.

### Derivation

Consider the standard basis vectors after rotation:

$$
\hat{e}_x' = \begin{bmatrix} \cos\theta \\ \sin\theta \end{bmatrix}, \qquad
\hat{e}_y' = \begin{bmatrix} -\sin\theta \\ \cos\theta \end{bmatrix}
$$

Placing them as columns gives $R(\theta) = [\hat{e}_x' \;\; \hat{e}_y']$.

---

## 2. Orthogonality of $R(\theta)$

A matrix $R$ is a **proper rotation** (belongs to $SO(2)$) if and only if:

1. $R^T R = I$ (orthogonality)
2. $\det R = +1$ (proper, i.e. no reflection)

### Proof of $R^T R = I$

$$
R^T R =
\begin{bmatrix} \cos\theta & \sin\theta \\ -\sin\theta & \cos\theta \end{bmatrix}
\begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}
$$

Multiplying entry-by-entry:

$$
(R^T R)_{11} = \cos^2\theta + \sin^2\theta = 1
$$

$$
(R^T R)_{12} = -\cos\theta\sin\theta + \sin\theta\cos\theta = 0
$$

$$
(R^T R)_{21} = \sin\theta\cos\theta - \cos\theta\sin\theta = 0
$$

$$
(R^T R)_{22} = \sin^2\theta + \cos^2\theta = 1
$$

Therefore $R^T R = I$. Because $R^T R = I$ we also have $R^{-1} = R^T$.

### Proof of $\det R = 1$

$$
\det R = \cos\theta \cdot \cos\theta - (-\sin\theta) \cdot \sin\theta = \cos^2\theta + \sin^2\theta = 1
$$

$\blacksquare$

---

## 3. Homogeneous Coordinates

Pure rotation cannot represent translation. We embed 2D points into
**homogeneous coordinates** by appending a 1:

$$
\tilde{\mathbf{p}} = \begin{bmatrix} x \\ y \\ 1 \end{bmatrix}
$$

This lets us combine rotation and translation into a single $3\times 3$
matrix multiplication.

---

## 4. The 3×3 Homogeneous Transform

Given a rotation $R \in SO(2)$ and a translation $\mathbf{t} = (t_x, t_y)^T$,
the **homogeneous transformation matrix** is:

$$
T = \begin{bmatrix} R & \mathbf{t} \\ 0 & 0 & 1 \end{bmatrix}
= \begin{bmatrix}
\cos\theta & -\sin\theta & t_x \\
\sin\theta &  \cos\theta & t_y \\
0 & 0 & 1
\end{bmatrix}
$$

Applying it to a point:

$$
\tilde{\mathbf{p}}' = T \, \tilde{\mathbf{p}}
= \begin{bmatrix}
R\,\mathbf{p} + \mathbf{t} \\
1
\end{bmatrix}
$$

which performs the rotation *and* translation in one step.

---

## 5. Composition of Transforms

If frame {1} is described relative to frame {0} by $T_{01}$, and frame {2}
is described relative to frame {1} by $T_{12}$, then frame {2} relative to
frame {0} is:

$$
T_{02} = T_{01} \cdot T_{12}
$$

**Proof** (by block multiplication):

$$
T_{01} T_{12} =
\begin{bmatrix} R_{01} & \mathbf{t}_{01} \\ \mathbf{0}^T & 1 \end{bmatrix}
\begin{bmatrix} R_{12} & \mathbf{t}_{12} \\ \mathbf{0}^T & 1 \end{bmatrix}
= \begin{bmatrix} R_{01} R_{12} & R_{01}\,\mathbf{t}_{12} + \mathbf{t}_{01} \\ \mathbf{0}^T & 1 \end{bmatrix}
$$

which is itself a valid homogeneous transform with rotation $R_{02} = R_{01} R_{12}$
and translation $\mathbf{t}_{02} = R_{01}\,\mathbf{t}_{12} + \mathbf{t}_{01}$.

---

## 6. Inverse of a Homogeneous Transform

Because $R^{-1} = R^T$ for rotation matrices, the inverse of $T$ is:

$$
T^{-1} = \begin{bmatrix} R^T & -R^T \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix}
$$

### Proof

$$
T \, T^{-1} =
\begin{bmatrix} R & \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix}
\begin{bmatrix} R^T & -R^T \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix}
= \begin{bmatrix} R R^T & -R R^T \mathbf{t} + \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix}
= \begin{bmatrix} I & \mathbf{0} \\ \mathbf{0}^T & 1 \end{bmatrix}
= I_{3\times 3}
$$

$\blacksquare$

---

## Summary of Key Identities

| Property | Formula |
|---|---|
| Rotation matrix | $R(\theta) = \begin{bmatrix} \cos\theta & -\sin\theta \\ \sin\theta & \cos\theta \end{bmatrix}$ |
| Orthogonality | $R^T R = I, \quad \det R = 1$ |
| Inverse rotation | $R^{-1} = R^T = R(-\theta)$ |
| Homogeneous transform | $T = \begin{bmatrix} R & \mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix}$ |
| Composition | $T_{02} = T_{01} \cdot T_{12}$ |
| Inverse transform | $T^{-1} = \begin{bmatrix} R^T & -R^T\mathbf{t} \\ \mathbf{0}^T & 1 \end{bmatrix}$ |
