"""Host Python parity tests for 2WD differential odometry + pure pursuit."""

import math
from pathlib import Path
import sys

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "common" / "python"))
sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "path_tracking" / "pure_pursuit" / "python"))

from pure_pursuit import PurePursuitController  # noqa: E402
from transforms import angle_wrap  # noqa: E402


def test_2wd_odometry_and_pure_pursuit_loop() -> None:
    """2WD odometry updates accurately and Pure Pursuit steers toward straight path."""
    wheel_r = 0.05
    track_w = 0.20
    ticks_per_rev = 1000
    m_per_tick = (2.0 * math.pi * wheel_r) / ticks_per_rev

    x, y, theta = 0.0, -0.4, 0.0
    path = np.column_stack([np.linspace(0.0, 5.0, 50), np.zeros(50)])
    pp = PurePursuitController(wheelbase=track_w, lookahead_base=0.4, lookahead_gain=0.1)

    for _ in range(80):
        delta, _, _ = pp.compute_steering(x, y, theta, 0.4, path)
        v = 0.4
        omega = (v / track_w) * math.tan(delta)
        vl = v - 0.5 * omega * track_w
        vr = v + 0.5 * omega * track_w
        dt = 0.05
        dl_ticks = round((vl * dt) / m_per_tick)
        dr_ticks = round((vr * dt) / m_per_tick)
        ds = 0.5 * (dl_ticks + dr_ticks) * m_per_tick
        dth = (dr_ticks - dl_ticks) * m_per_tick / track_w
        x += ds * math.cos(theta + 0.5 * dth)
        y += ds * math.sin(theta + 0.5 * dth)
        theta = angle_wrap(theta + dth)

    assert abs(y) < 0.08
