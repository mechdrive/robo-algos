# 6-DOF Jacobian Inverse Kinematics (Damped Least Squares)

![6-DOF Jacobian IK 3D Demo](assets/demo.gif)

## What Is This?

Solves full 6-DOF position + orientation inverse kinematics for a serial manipulator using the **geometric Jacobian** $J(q) \in \mathbb{R}^{6\times 6}$ and **Damped Least Squares (DLS)** iteration:

$$\Delta q = J^T (J J^T + \lambda^2 I)^{-1} \mathbf{e}$$

Unlike naive pseudoinverse $J^+$, DLS stays well-conditioned near kinematic singularities.

## How to Run

```bash
python kinematics/jacobian_ik_6dof/python/jacobian_ik_6dof.py
python kinematics/jacobian_ik_6dof/python/jacobian_ik_6dof.py --no-show --save-gif kinematics/jacobian_ik_6dof/assets/demo.gif
pytest kinematics/jacobian_ik_6dof/python/test_jacobian_ik_6dof.py -v
```
