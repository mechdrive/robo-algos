"""
PID Controller with anti-windup and output saturation.

Implements the discrete PID control law:
    u[k] = Kp * e[k] + Ki * I[k] + Kd * (e[k] - e[k-1]) / dt

where I[k] is clamped for anti-windup and u[k] is clamped for output saturation.
"""

from __future__ import annotations

from pathlib import Path


class PIDController:
    """Discrete PID controller with anti-windup and output saturation."""

    def __init__(
        self,
        Kp: float,
        Ki: float,
        Kd: float,
        dt: float,
        output_min: float = float("-inf"),
        output_max: float = float("inf"),
        integral_max: float = float("inf"),
    ) -> None:
        """
        Initialise the PID controller.

        Args:
            Kp: Proportional gain.
            Ki: Integral gain.
            Kd: Derivative gain.
            dt: Sample time in seconds.
            output_min: Minimum control output (saturation lower bound).
            output_max: Maximum control output (saturation upper bound).
            integral_max: Maximum absolute value of the integral accumulator
                          (anti-windup clamp).
        """
        if dt <= 0:
            raise ValueError("Sample time dt must be positive.")

        self.Kp = Kp
        self.Ki = Ki
        self.Kd = Kd
        self.dt = dt
        self.output_min = output_min
        self.output_max = output_max
        self.integral_max = integral_max

        # Internal state
        self._integral: float = 0.0
        self._prev_error: float = 0.0
        self._first_update: bool = True

    def update(self, setpoint: float, measurement: float) -> float:
        """
        Compute the PID control output.

        Args:
            setpoint: Desired value.
            measurement: Current measured value.

        Returns:
            Control output u, clamped to [output_min, output_max].
        """
        error = setpoint - measurement

        # --- Proportional term ---
        p_term = self.Kp * error

        # --- Integral term with anti-windup ---
        self._integral += error * self.dt
        # Clamp integral accumulator (anti-windup)
        self._integral = max(
            -self.integral_max, min(self.integral_max, self._integral)
        )
        i_term = self.Ki * self._integral

        # --- Derivative term ---
        if self._first_update:
            d_term = 0.0
            self._first_update = False
        else:
            d_term = self.Kd * (error - self._prev_error) / self.dt

        self._prev_error = error

        # --- Compute total output ---
        output = p_term + i_term + d_term

        # --- Output saturation ---
        output = max(self.output_min, min(self.output_max, output))

        return output

    def reset(self) -> None:
        """Reset all internal state."""
        self._integral = 0.0
        self._prev_error = 0.0
        self._first_update = True


def simulate_first_order_plant(
    pid: PIDController,
    setpoint: float,
    x0: float,
    a: float,
    b: float,
    dt: float,
    n_steps: int,
) -> tuple[list[float], list[float], list[float]]:
    """
    Simulate a first-order plant: dx/dt = -a*x + b*u

    Args:
        pid: PID controller instance.
        setpoint: Desired output value.
        x0: Initial state.
        a: Plant pole (positive for stable plant).
        b: Input gain.
        dt: Time step (should match PID dt).
        n_steps: Number of simulation steps.

    Returns:
        Tuple of (time, state, control) lists.
    """
    t_hist: list[float] = []
    x_hist: list[float] = []
    u_hist: list[float] = []

    x = x0
    for k in range(n_steps):
        t = k * dt
        u = pid.update(setpoint, x)

        t_hist.append(t)
        x_hist.append(x)
        u_hist.append(u)

        # Forward Euler integration of dx/dt = -a*x + b*u
        dx = (-a * x + b * u) * dt
        x += dx

    return t_hist, x_hist, u_hist


def main(save_path: str | None = None, show: bool = True) -> None:
    """Run step response comparison for P, PI, and PID controllers."""
    try:
        import matplotlib.pyplot as plt

        has_matplotlib = True
    except ImportError:
        has_matplotlib = False

    # Plant parameters: dx/dt = -a*x + b*u
    a = 1.0  # stable pole at s = -1
    b = 1.0  # input gain
    dt = 0.01  # sample time (seconds)
    n_steps = 1000  # 10 seconds of simulation
    setpoint = 1.0  # step reference
    x0 = 0.0  # initial state

    # Controller configurations
    configs = [
        ("P-only  (Kp=2.0)", PIDController(Kp=2.0, Ki=0.0, Kd=0.0, dt=dt)),
        ("PI      (Kp=2.0, Ki=1.0)", PIDController(Kp=2.0, Ki=1.0, Kd=0.0, dt=dt)),
        (
            "PID     (Kp=2.0, Ki=1.0, Kd=0.5)",
            PIDController(Kp=2.0, Ki=1.0, Kd=0.5, dt=dt),
        ),
    ]

    print("Step Response Comparison")
    print("=" * 50)

    results = []
    for label, pid in configs:
        pid.reset()
        t_hist, x_hist, u_hist = simulate_first_order_plant(
            pid, setpoint, x0, a, b, dt, n_steps
        )
        results.append((label, t_hist, x_hist, u_hist))

        final_value = x_hist[-1]
        ss_error = setpoint - final_value
        print(f"  {label}")
        print(f"    Final value : {final_value:.4f}")
        print(f"    SS error    : {ss_error:.6f}")
        print()

    # Plot if matplotlib is available
    if has_matplotlib:
        fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(10, 7), sharex=True)

        for label, t_hist, x_hist, u_hist in results:
            ax1.plot(t_hist, x_hist, label=label)
            ax2.plot(t_hist, u_hist, label=label)

        ax1.axhline(y=setpoint, color="k", linestyle="--", alpha=0.5, label="Setpoint")
        ax1.set_ylabel("Output y(t)")
        ax1.set_title("PID Step Response — First-Order Plant: dx/dt = -x + u")
        ax1.legend()
        ax1.grid(True, alpha=0.3)

        ax2.set_xlabel("Time (s)")
        ax2.set_ylabel("Control u(t)")
        ax2.set_title("Control Effort")
        ax2.legend()
        ax2.grid(True, alpha=0.3)

        plt.tight_layout()
        out_file = save_path or str(
            Path(__file__).resolve().parent.parent / "assets" / "pid_step_response.png"
        )
        Path(out_file).parent.mkdir(parents=True, exist_ok=True)
        plt.savefig(out_file, dpi=150)
        print(f"Plot saved to {out_file}")
        if show:
            plt.show()
        else:
            plt.close(fig)
    else:
        print("(matplotlib not installed — skipping plot)")


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="PID Step Response Demo")
    parser.add_argument("--save", type=str, default=None, help="Output plot path")
    parser.add_argument("--no-show", action="store_true", help="Do not open interactive window")
    args = parser.parse_args()
    main(save_path=args.save, show=not args.no_show)
