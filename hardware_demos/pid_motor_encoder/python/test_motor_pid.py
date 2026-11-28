"""Host Python test verifying quadrature encoder speed conversion + PID motor loop."""

import math
from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "control" / "pid" / "python"))

from pid import PIDController  # noqa: E402


def test_motor_encoder_pid_regulation() -> None:
    """Closed-loop DC motor speed regulated from simulated encoder ticks."""
    ticks_per_rev = 360
    dt = 0.02
    pid = PIDController(Kp=15.0, Ki=30.0, Kd=0.2, dt=dt, output_min=0.0, output_max=255.0, integral_max=100.0)
    omega = 0.0
    target = 12.0
    for _ in range(200):
        ticks = round((omega * dt / (2.0 * math.pi)) * ticks_per_rev)
        measured_omega = (ticks / ticks_per_rev) * (2.0 * math.pi) / dt
        pwm = pid.update(target, measured_omega)
        omega += (-3.0 * omega + 0.2 * pwm) * dt
    assert abs(omega - target) < 0.5
