# Theory — Inverse Kinematics of a 2-DOF Planar Arm

## 1. Problem Statement

Given a 2-DOF planar arm with revolute joints and link lengths $L_1$, $L_2$,
find joint angles $(q_1, q_2)$ such that the end-effector reaches a target
position $(x, y)$.

The **forward kinematics** equations are:

$$
x = L_1 \cos q_1 + L_2 \cos(q_1 + q_2)
$$

$$
y = L_1 \sin q_1 + L_2 \sin(q_1 + q_2)
$$

We must *invert* these to find $q_1$ and $q_2$.

---

## 2. Reachability

The end-effector can only reach positions within the **annular workspace**:

$$
|L_1 - L_2| \;\le\; \sqrt{x^2 + y^2} \;\le\; L_1 + L_2
$$

- **Outer boundary** ($r = L_1 + L_2$): arm fully extended.
- **Inner boundary** ($r = |L_1 - L_2|$): arm fully folded back.
- If $L_1 = L_2$, the inner boundary collapses to the origin.

---

## 3. Solving for $q_2$ — Law of Cosines

Square and add the FK equations:

$$
x^2 + y^2 = L_1^2 + L_2^2 + 2 L_1 L_2 \cos q_2
$$

**Derivation.** Expand the FK:

$$
x^2 + y^2 = (L_1 \cos q_1 + L_2 \cos(q_1+q_2))^2 + (L_1 \sin q_1 + L_2 \sin(q_1+q_2))^2
$$

Expanding and using $\cos^2\theta + \sin^2\theta = 1$ and the cosine addition
formula:

$$
x^2 + y^2 = L_1^2 + L_2^2 + 2L_1 L_2 [\cos q_1 \cos(q_1+q_2) + \sin q_1 \sin(q_1+q_2)]
$$

The bracket simplifies to $\cos q_2$ (angle subtraction identity), giving:

$$
x^2 + y^2 = L_1^2 + L_2^2 + 2 L_1 L_2 \cos q_2
$$

Rearranging:

$$
\cos q_2 = \frac{x^2 + y^2 - L_1^2 - L_2^2}{2 L_1 L_2}
$$

Let $c_2 = \cos q_2$. For a reachable target, $|c_2| \le 1$.

We recover $q_2$ using:

$$
q_2 = \operatorname{atan2}\!\bigl(\pm\sqrt{1 - c_2^2},\; c_2\bigr)
$$

The **$\pm$** sign yields the two solutions:

| Sign | Configuration |
|------|---------------|
| $+\sqrt{\cdot}$ | **Elbow-up** ($q_2 > 0$) |
| $-\sqrt{\cdot}$ | **Elbow-down** ($q_2 < 0$) |

---

## 4. Solving for $q_1$

With $q_2$ known, define auxiliary variables:

$$
k_1 = L_1 + L_2 \cos q_2, \qquad k_2 = L_2 \sin q_2
$$

The FK equations become:

$$
x = k_1 \cos q_1 - k_2 \sin q_1
$$

$$
y = k_1 \sin q_1 + k_2 \cos q_1
$$

We can write:

$$
q_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(k_2, k_1)
$$

**Proof.** From the two equations above:

$$
\operatorname{atan2}(y, x) = \operatorname{atan2}(k_1 \sin q_1 + k_2 \cos q_1,\; k_1 \cos q_1 - k_2 \sin q_1)
$$

Factoring out the rotation:

$$
\operatorname{atan2}(y, x) = q_1 + \operatorname{atan2}(k_2, k_1)
$$

Hence:

$$
q_1 = \operatorname{atan2}(y, x) - \operatorname{atan2}(L_2 \sin q_2,\; L_1 + L_2 \cos q_2)
$$

---

## 5. Two Solutions

For every reachable target that is **not** on a workspace boundary, there
are exactly **two** solutions $(q_1^{(a)}, q_2^{(a)})$ and
$(q_1^{(b)}, q_2^{(b)})$.

| Solution | $q_2$ sign of $\sin q_2$ | Common name |
|----------|--------------------------|-------------|
| A | $\sin q_2 > 0$ | Elbow-up |
| B | $\sin q_2 < 0$ | Elbow-down |

Both produce the same end-effector position but different **elbow**
positions, which matters for obstacle avoidance, joint limits, and
manipulability.

---

## 6. Singularities

A **singularity** occurs when the Jacobian loses rank, meaning the arm
cannot generate velocity in some direction.

For the 2-DOF arm the Jacobian determinant is:

$$
\det J = L_1 L_2 \sin q_2
$$

The singularity condition is $\sin q_2 = 0$, i.e. $q_2 = 0$ or $q_2 = \pi$:

| $q_2$ | Geometry | Workspace location |
|-------|----------|--------------------|
| $0$ | Arm fully extended | Outer boundary $r = L_1 + L_2$ |
| $\pi$ | Arm folded back | Inner boundary $r = \|L_1 - L_2\|$ |

At a singularity:
- The two IK solutions merge into one.
- The arm cannot move radially — only tangentially.
- Small motions in the singular direction require infinite joint velocities.

---

## 7. Analytical vs. Numerical IK

| Aspect | Analytical | Numerical |
|--------|-----------|-----------|
| **Availability** | Only for simple kinematic chains | General — any chain |
| **Speed** | O(1) closed-form evaluation | Iterative, varies |
| **All solutions** | Enumerates all branches | Finds one (depends on seed) |
| **Singularity handling** | Explicit detection | May diverge near singularities |
| **Implementation** | Chain-specific derivation | Generic algorithm (Newton-Raphson, Jacobian pseudo-inverse, CCD, FABRIK) |

For the 2-DOF planar arm the analytical solution is preferred because it is
exact, instantaneous, and returns both configurations.

---

## 8. Summary Algorithm

```
function IK(x, y, L1, L2):
    r² = x² + y²
    if r < |L1 - L2| or r > L1 + L2:
        return UNREACHABLE

    cos_q2 = (r² - L1² - L2²) / (2·L1·L2)
    sin_q2 = ±sqrt(1 - cos_q2²)

    q2 = atan2(sin_q2, cos_q2)
    q1 = atan2(y, x) - atan2(L2·sin_q2, L1 + L2·cos_q2)

    return (q1, q2)   # call twice for both ± branches
```

---

## References

1. Craig, J. J., *Introduction to Robotics: Mechanics and Control*, 4th ed., Ch. 4.
2. Spong, Hutchinson & Vidyasagar, *Robot Modeling and Control*, Ch. 3.
3. Lynch, K. M. & Park, F. C., *Modern Robotics: Mechanics, Planning, and Control*, Ch. 6.
