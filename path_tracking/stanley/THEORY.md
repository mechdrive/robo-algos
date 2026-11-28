# Theory — Stanley Path Tracking Controller

## 1. Control Law

Measured from the **front axle** $(x_f, y_f) = (x + L\cos\theta,\; y + L\sin\theta)$:

1. **Heading error:** $\psi_e = \operatorname{wrap}(\theta_{\text{path}} - \theta)$.
2. **Signed cross-track error** $e$: projection of vector $(\mathbf{p}_{\text{front}} - \mathbf{p}_{\text{nearest}})$ onto the path left-normal $[-\sin\theta_{\text{path}}, \cos\theta_{\text{path}}]$ (or sign so negative $e$ steers left onto the path). Specifically, with unit path tangent $\hat{t} = [\cos\theta_p, \sin\theta_p]$ and displacement $\mathbf{d} = \mathbf{p}_f - \mathbf{p}_{\text{nearest}}$:
   $$e_{\text{signed}} = \sin(\theta_p) d_x - \cos(\theta_p) d_y$$
   (positive when vehicle is to the right of the path, demanding positive/left steering).
3. **Steering angle:**

$$\delta = \operatorname{clamp}\left(\psi_e + \operatorname{atan2}(k \, e_{\text{signed}},\; v + k_{\text{soft}}),\; -\delta_{\max},\; \delta_{\max}\right)$$

## 2. Stability Intuition

- Small $e$: $\operatorname{atan2}(ke, v) \approx \frac{ke}{v}$, giving $\dot{e} = -v\sin(\delta - \psi_e) \approx -ke$ (exponential decay $e(t) = e_0 e^{-kt}$).
- Large $e$: $\operatorname{atan2}(ke, v) \to \pm\frac{\pi}{2}$, smoothly turning the front wheels perpendicular to the path until intercept.

## 3. References

- G. Hoffmann et al., "Autonomous Automobile Trajectory Tracking for Off-Road Driving," *IEEE ITSC*, 2007.
