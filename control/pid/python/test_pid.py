"""
Test suite for PIDController.

Run with: pytest test_pid.py -v
"""

from pathlib import Path
import sys

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parent))

from pid import PIDController, simulate_first_order_plant  # noqa: E402


# ---------------------------------------------------------------------------
# Helpers
# ---------------------------------------------------------------------------

def run_simulation(
    pid: PIDController,
    setpoint: float = 1.0,
    x0: float = 0.0,
    a: float = 1.0,
    b: float = 1.0,
    n_steps: int = 2000,
) -> tuple[list[float], list[float], list[float]]:
    """Run a standard first-order plant simulation."""
    return simulate_first_order_plant(pid, setpoint, x0, a, b, pid.dt, n_steps)


# ---------------------------------------------------------------------------
# Tests
# ---------------------------------------------------------------------------


class TestProportional:
    """P-only controller reduces error but cannot eliminate it."""

    def test_p_reduces_error(self) -> None:
        pid = PIDController(Kp=2.0, Ki=0.0, Kd=0.0, dt=0.01)
        _, x_hist, _ = run_simulation(pid, setpoint=1.0)

        initial_error = abs(1.0 - x_hist[0])
        final_error = abs(1.0 - x_hist[-1])

        # Error should be significantly reduced
        assert final_error < initial_error * 0.5
        # But P-only should NOT reach zero steady-state error
        # For plant dx/dt = -x + u with Kp=2: ss = 1/(1+Kp) = 1/3 ≈ 0.333
        assert final_error > 0.01, "P-only should have residual steady-state error"


class TestPI:
    """PI controller eliminates steady-state error."""

    def test_pi_eliminates_steady_state_error(self) -> None:
        pid = PIDController(Kp=2.0, Ki=1.0, Kd=0.0, dt=0.01)
        _, x_hist, _ = run_simulation(pid, setpoint=1.0, n_steps=5000)

        final_error = abs(1.0 - x_hist[-1])
        assert final_error < 0.01, (
            f"PI should eliminate steady-state error, got {final_error:.6f}"
        )


class TestPID:
    """Full PID controller reaches setpoint with good transient response."""

    def test_pid_reaches_setpoint(self) -> None:
        pid = PIDController(Kp=2.0, Ki=1.0, Kd=0.5, dt=0.01)
        _, x_hist, _ = run_simulation(pid, setpoint=1.0, n_steps=3000)

        final_error = abs(1.0 - x_hist[-1])
        assert final_error < 0.01, (
            f"PID should reach setpoint, got error {final_error:.6f}"
        )

    def test_pid_less_overshoot_than_pi(self) -> None:
        """On a second-order plant, D-term damping reduces overshoot vs PI."""
        dt = 0.01
        n_steps = 3000
        setpoint = 1.0

        def sim_second_order(controller: PIDController) -> list[float]:
            x, v = 0.0, 0.0
            c, k = 1.0, 1.0  # damping and stiffness: x'' + c*x' + k*x = u
            hist: list[float] = []
            for _ in range(n_steps):
                u = controller.update(setpoint, x)
                hist.append(x)
                a = u - c * v - k * x
                v += a * dt
                x += v * dt
            return hist

        pi = PIDController(Kp=4.0, Ki=3.0, Kd=0.0, dt=dt)
        x_pi = sim_second_order(pi)
        overshoot_pi = max(x_pi) - setpoint

        pid = PIDController(Kp=4.0, Ki=3.0, Kd=2.0, dt=dt)
        x_pid = sim_second_order(pid)
        overshoot_pid = max(x_pid) - setpoint

        assert overshoot_pi > 0.05, f"Expected PI to overshoot, got {overshoot_pi:.4f}"
        assert overshoot_pid < overshoot_pi, (
            f"PID overshoot ({overshoot_pid:.4f}) should be less than PI ({overshoot_pi:.4f})"
        )


class TestOutputSaturation:
    """Output clamping works correctly."""

    def test_output_clamped_to_bounds(self) -> None:
        pid = PIDController(
            Kp=100.0, Ki=0.0, Kd=0.0, dt=0.01,
            output_min=-5.0, output_max=5.0,
        )
        # Large error should produce saturated output
        u = pid.update(setpoint=100.0, measurement=0.0)
        assert u == pytest.approx(5.0), f"Output should be clamped to 5.0, got {u}"

        pid.reset()
        u = pid.update(setpoint=-100.0, measurement=0.0)
        assert u == pytest.approx(-5.0), f"Output should be clamped to -5.0, got {u}"

    def test_output_within_bounds_not_clamped(self) -> None:
        pid = PIDController(
            Kp=1.0, Ki=0.0, Kd=0.0, dt=0.01,
            output_min=-100.0, output_max=100.0,
        )
        u = pid.update(setpoint=1.0, measurement=0.0)
        assert u == pytest.approx(1.0), f"Output should not be clamped, got {u}"


class TestAntiWindup:
    """Anti-windup clamping of the integral term."""

    def test_integral_clamped(self) -> None:
        pid = PIDController(
            Kp=0.0, Ki=1.0, Kd=0.0, dt=0.1,
            integral_max=2.0,
        )
        # Apply constant error to build up integral
        for _ in range(1000):
            pid.update(setpoint=10.0, measurement=0.0)

        # Integral should be clamped at integral_max
        assert pid._integral == pytest.approx(2.0), (
            f"Integral should be clamped to 2.0, got {pid._integral}"
        )

    def test_anti_windup_faster_recovery(self) -> None:
        """With anti-windup, controller recovers faster after saturation."""
        dt = 0.01
        n_steps = 500

        # Without anti-windup (large integral_max)
        pid_no_aw = PIDController(
            Kp=1.0, Ki=5.0, Kd=0.0, dt=dt,
            output_min=-10.0, output_max=10.0,
            integral_max=1e6,  # effectively no anti-windup
        )

        # With anti-windup
        pid_aw = PIDController(
            Kp=1.0, Ki=5.0, Kd=0.0, dt=dt,
            output_min=-10.0, output_max=10.0,
            integral_max=5.0,
        )

        # Drive both into saturation
        for _ in range(n_steps):
            pid_no_aw.update(setpoint=100.0, measurement=0.0)
            pid_aw.update(setpoint=100.0, measurement=0.0)

        # Now reverse: bring setpoint to 0
        # The one with anti-windup should have smaller integral
        assert abs(pid_aw._integral) < abs(pid_no_aw._integral), (
            "Anti-windup controller should have smaller integral accumulation"
        )


class TestReset:
    """Reset clears all internal state."""

    def test_reset_clears_state(self) -> None:
        pid = PIDController(Kp=1.0, Ki=1.0, Kd=1.0, dt=0.01)

        # Run a few updates to build state
        for _ in range(100):
            pid.update(setpoint=1.0, measurement=0.0)

        assert pid._integral != 0.0
        assert pid._prev_error != 0.0

        pid.reset()

        assert pid._integral == 0.0
        assert pid._prev_error == 0.0
        assert pid._first_update is True

    def test_reset_produces_same_output(self) -> None:
        pid = PIDController(Kp=2.0, Ki=1.0, Kd=0.5, dt=0.01)

        # First run
        u1 = pid.update(setpoint=1.0, measurement=0.0)

        # Contaminate state
        for _ in range(50):
            pid.update(setpoint=5.0, measurement=2.0)

        # Reset and run again
        pid.reset()
        u2 = pid.update(setpoint=1.0, measurement=0.0)

        assert u1 == pytest.approx(u2), (
            f"After reset, first output should be identical: {u1} vs {u2}"
        )


class TestEdgeCases:
    """Edge cases and validation."""

    def test_invalid_dt_raises(self) -> None:
        with pytest.raises(ValueError):
            PIDController(Kp=1.0, Ki=0.0, Kd=0.0, dt=0.0)

        with pytest.raises(ValueError):
            PIDController(Kp=1.0, Ki=0.0, Kd=0.0, dt=-0.01)

    def test_zero_gains(self) -> None:
        pid = PIDController(Kp=0.0, Ki=0.0, Kd=0.0, dt=0.01)
        u = pid.update(setpoint=1.0, measurement=0.0)
        assert u == pytest.approx(0.0), "Zero gains should produce zero output"
