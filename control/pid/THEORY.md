# PID Controller — Theory

## 1. The PID Control Law

A PID controller combines three terms to compute a control signal $u(t)$ from the error $e(t) = r(t) - y(t)$, where $r(t)$ is the setpoint (reference) and $y(t)$ is the measured process variable.

### 1.1 Proportional Term (P)

$$u_P(t) = K_p \, e(t)$$

- Produces an output **proportional to the current error**.
- Higher $K_p$ yields faster response but may cause oscillation.
- **Cannot eliminate steady-state error** in systems with a finite DC gain — a constant offset remains when the loop gain is insufficient.

### 1.2 Integral Term (I)

$$u_I(t) = K_i \int_0^t e(\tau) \, d\tau$$

- Accumulates past error over time.
- **Eliminates steady-state error**: as long as any error persists, the integral grows, increasing the control effort until the error reaches zero.
- Excessive $K_i$ causes overshoot and oscillation.

### 1.3 Derivative Term (D)

$$u_D(t) = K_d \frac{de(t)}{dt}$$

- Responds to the **rate of change** of the error.
- Provides a **damping** effect, reducing overshoot and improving transient response.
- Sensitive to measurement noise — a low-pass filter on the derivative is often necessary in practice.

### 1.4 Combined PID Output

$$u(t) = K_p \, e(t) + K_i \int_0^t e(\tau) \, d\tau + K_d \frac{de(t)}{dt}$$

In transfer-function form:

$$C(s) = K_p + \frac{K_i}{s} + K_d s = K_p \left(1 + \frac{1}{T_i s} + T_d s\right)$$

where $T_i = K_p / K_i$ is the integral time and $T_d = K_d / K_p$ is the derivative time.

---

## 2. Discrete-Time Implementation

For digital controllers running at a fixed sample time $\Delta t$, we discretise each term.

### 2.1 Discrete Error

$$e[k] = r[k] - y[k]$$

### 2.2 Discrete Proportional Term

$$u_P[k] = K_p \, e[k]$$

### 2.3 Discrete Integral Term (Rectangular / Euler Integration)

$$I[k] = I[k-1] + e[k] \, \Delta t$$

$$u_I[k] = K_i \, I[k]$$

Alternatively, using trapezoidal integration for better accuracy:

$$I[k] = I[k-1] + \frac{e[k] + e[k-1]}{2} \, \Delta t$$

### 2.4 Discrete Derivative Term (Backward Difference)

$$u_D[k] = K_d \, \frac{e[k] - e[k-1]}{\Delta t}$$

### 2.5 Complete Discrete PID

$$u[k] = K_p \, e[k] + K_i \, I[k] + K_d \, \frac{e[k] - e[k-1]}{\Delta t}$$

This is the **positional** (absolute) form. An equivalent **velocity** (incremental) form computes only the change $\Delta u[k] = u[k] - u[k-1]$.

---

## 3. Anti-Windup

### 3.1 The Windup Problem

When the actuator saturates (e.g., a motor at maximum voltage), the integral term continues to accumulate error. When the error eventually reverses sign, the large integral value must "unwind" before the controller can respond, causing significant overshoot and slow recovery.

### 3.2 Clamping Anti-Windup

The simplest and most common strategy: **clamp the integral accumulator** to a maximum magnitude.

$$I[k] = \text{clamp}\!\big(I[k-1] + e[k]\,\Delta t,\; -I_{\max},\; I_{\max}\big)$$

This prevents the integral from growing beyond a bound, ensuring rapid recovery when the error reverses.

### 3.3 Conditional Integration

Stop integrating when the output is saturated **and** the error has the same sign as the integral:

$$I[k] = \begin{cases}
I[k-1] + e[k]\,\Delta t & \text{if } |u[k]| < u_{\max} \text{ or } \text{sign}(e[k]) \neq \text{sign}(I[k-1]) \\
I[k-1] & \text{otherwise}
\end{cases}$$

### 3.4 Back-Calculation

Feed back the difference between the saturated and unsaturated output to the integrator:

$$I[k] = I[k-1] + e[k]\,\Delta t + \frac{1}{T_t}(u_{\text{sat}}[k] - u_{\text{unsat}}[k])\,\Delta t$$

where $T_t$ is a tracking time constant, often set to $\sqrt{T_i \cdot T_d}$.

---

## 4. Output Saturation

Physical actuators have limits. The final output is clamped:

$$u_{\text{out}}[k] = \text{clamp}\!\big(u[k],\; u_{\min},\; u_{\max}\big)$$

where

$$\text{clamp}(x, a, b) = \max(a, \min(x, b))$$

---

## 5. Tuning Methods

### 5.1 Ziegler-Nichols Ultimate Gain Method

1. Set $K_i = 0$ and $K_d = 0$.
2. Increase $K_p$ from zero until the system exhibits **sustained oscillations** at the **ultimate gain** $K_u$.
3. Measure the **ultimate period** $T_u$ of the oscillations.
4. Set PID gains according to:

| Controller | $K_p$ | $T_i$ | $T_d$ |
|------------|-------------------|-------------------|---------------------|
| P | $0.50\,K_u$ | — | — |
| PI | $0.45\,K_u$ | $T_u / 1.2$ | — |
| PID | $0.60\,K_u$ | $T_u / 2.0$ | $T_u / 8.0$ |

Recall $K_i = K_p / T_i$ and $K_d = K_p \cdot T_d$.

### 5.2 Ziegler-Nichols Step Response Method

Apply a step input to the open-loop plant and measure:
- **Delay time** $L$: time before the response begins to change
- **Time constant** $T$: time for the response to reach ~63% of its final value

Then:

| Controller | $K_p$ | $T_i$ | $T_d$ |
|------------|---------------------|-------------------|---------------------|
| P | $T / L$ | — | — |
| PI | $0.9\,T / L$ | $L / 0.3$ | — |
| PID | $1.2\,T / L$ | $2L$ | $0.5L$ |

### 5.3 Cohen-Coon, IMC, and Other Methods

- **Cohen-Coon**: Improves on Z-N for processes with large dead time.
- **Internal Model Control (IMC)**: Provides a single tuning parameter (desired closed-loop time constant).
- **Relay feedback**: Auto-tuning method to find $K_u$ and $T_u$ automatically.
- **Model-based**: If a plant model is available, optimisation can be used to minimise ISE, IAE, or ITAE cost functions.

---

## 6. Stability Analysis

### 6.1 Closed-Loop Transfer Function

For a plant $G(s)$ and PID controller $C(s)$:

$$T(s) = \frac{C(s)\,G(s)}{1 + C(s)\,G(s)}$$

The system is stable if **all poles** of $T(s)$ lie in the **left half** of the complex $s$-plane.

### 6.2 Routh-Hurwitz Criterion

For a characteristic polynomial $a_n s^n + a_{n-1} s^{n-1} + \cdots + a_0 = 0$, construct the Routh array. The system is stable if and only if **all elements in the first column are positive** (for $a_n > 0$).

### 6.3 Root Locus

Plots the trajectories of the closed-loop poles as $K_p$ varies from 0 to $\infty$. Useful for visualising how gain affects stability and damping.

### 6.4 Bode Plot / Frequency Response

- **Gain margin** $G_m$: how much the gain can increase before instability (at the phase-crossover frequency where $\angle L(j\omega) = -180°$).
- **Phase margin** $\phi_m$: how much additional phase lag is tolerable (at the gain-crossover frequency where $|L(j\omega)| = 1$).
- Rules of thumb: $G_m > 6\,\text{dB}$ and $\phi_m > 30°$–$60°$ for robust stability.

### 6.5 Nyquist Criterion

The number of unstable closed-loop poles equals the number of unstable open-loop poles plus the number of clockwise encirclements of the point $(-1, 0)$ by the Nyquist plot of $L(j\omega) = C(j\omega)\,G(j\omega)$.

### 6.6 Effect of PID Terms on Stability

| Term | Phase contribution | Effect on stability |
|------|------------------------|---------------------------------------------|
| P | 0° | No phase change; gain alone can destabilise |
| I | −90° | Adds phase lag → reduces phase margin |
| D | +90° | Adds phase lead → increases phase margin |

A well-tuned PID balances the integral's lag with the derivative's lead to maintain adequate phase margin.

---

## 7. Practical Considerations

- **Derivative filtering**: Apply a first-order low-pass filter to the derivative term to attenuate high-frequency noise: $D(s) = \frac{K_d s}{1 + \tau_f s}$ where $\tau_f \approx T_d / N$ with $N \in [2, 20]$.
- **Derivative kick**: When the setpoint changes abruptly, the derivative of the error spikes. Computing the derivative on the measurement only ($-dy/dt$ instead of $de/dt$) avoids this.
- **Integral term initialisation (bumpless transfer)**: When switching from manual to automatic mode, initialise the integral to match the current output.
- **Sample time selection**: The sample period $\Delta t$ should be 4–10× smaller than the system's dominant time constant.
