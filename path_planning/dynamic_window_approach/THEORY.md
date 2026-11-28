# Theory — Dynamic Window Approach (DWA)

## 1. Dynamic Window in Velocity Space

Let the robot state be $[x, y, \theta, v, \omega]^T$. Over one control interval $\Delta t$, feasible velocities lie inside the intersection of hardware limits $V_s$ and dynamic acceleration bounds $V_d$:

$$V_d = \left[v - \dot{v}_{\max}\Delta t,\; v + \dot{v}_{\max}\Delta t\right] \times \left[\omega - \dot{\omega}_{\max}\Delta t,\; \omega + \dot{\omega}_{\max}\Delta t\right]$$

## 2. Objective Function

For each admissible $(v, \omega)$, simulate a horizon $T_{\text{pred}}$ and maximize:

$$G(v, \omega) = \alpha \cdot \operatorname{heading}(v, \omega) + \beta \cdot \operatorname{dist}(v, \omega) + \gamma \cdot \operatorname{velocity}(v, \omega)$$

- **Heading:** $\pi - |\operatorname{wrap}(\theta_{\text{goal}} - \theta_{\text{end}})|$ (or normalized $1 - |\Delta\theta|/\pi$)
- **Clearance:** minimum distance to any obstacle along the rollout (clipped and normalized; trajectories intersecting robot radius are rejected unless emergency braking applies)
- **Velocity:** normalized $v / v_{\max}$

## 3. Complexity

- **Time:** $O(N_v \cdot N_\omega \cdot N_{\text{steps}} \cdot M_{\text{obs}})$ per control cycle.
- **Space:** $O(N_{\text{steps}})$ temporary rollout buffer.

## 4. References

- D. Fox, W. Burgard, S. Thrun, "The Dynamic Window Approach to Collision Avoidance," *IEEE Robotics & Automation Magazine*, 1997.
