# 2WD Differential-Drive Odometry & Pure Pursuit

Integrates left/right wheel encoder displacements $(\Delta s_L, \Delta s_R)$ into 2D pose $(x, y, \theta)$ and converts Pure Pursuit steering/velocity commands $(v, \omega)$ into differential wheel velocities $(v_L, v_R)$.

## Equations

$$\Delta s = \frac{\Delta s_L + \Delta s_R}{2}, \qquad \Delta\theta = \frac{\Delta s_R - \Delta s_L}{W_{\text{track}}}$$

$$v_L = v - \frac{\omega W_{\text{track}}}{2}, \qquad v_R = v + \frac{\omega W_{\text{track}}}{2}$$
