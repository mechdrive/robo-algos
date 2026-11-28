# Denavit–Hartenberg (DH) Parameters

![DH Parameters 3D Arm Demo](assets/demo.gif)

## What Is This?

The **Denavit–Hartenberg (DH) convention** parameterizes each link/joint of an arbitrary $n$-DOF serial manipulator with just four scalars $(a_i, \alpha_i, d_i, \theta_i)$, turning forward kinematics into a clean product of $4\times 4$ homogeneous transforms $T_{0n} = A_1 A_2 \cdots A_n$.

## How to Run

```bash
python kinematics/dh_parameters/python/dh_parameters.py
python kinematics/dh_parameters/python/dh_parameters.py --no-show --save-gif kinematics/dh_parameters/assets/demo.gif
pytest kinematics/dh_parameters/python/test_dh_parameters.py -v
```
