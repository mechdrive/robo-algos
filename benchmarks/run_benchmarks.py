"""Benchmark runner for all implemented Python robotics algorithms (and optional C++ binary)."""

from __future__ import annotations

import csv
import math
from pathlib import Path
import subprocess
import sys
import time
from typing import Callable, Dict, List, Optional, Tuple

import numpy as np

ROOT = Path(__file__).resolve().parent.parent

# Add module paths cleanly
for rel in (
    "common/python",
    "kinematics/transforms_2d/python",
    "kinematics/forward_kinematics_2dof/python",
    "kinematics/inverse_kinematics_2dof/python",
    "kinematics/dh_parameters/python",
    "kinematics/jacobian_ik_6dof/python",
    "control/pid/python",
    "path_planning/dijkstra/python",
    "path_planning/astar/python",
    "path_planning/rrt/python",
    "path_planning/rrt_star/python",
    "path_planning/dynamic_window_approach/python",
    "localization/kalman_filter_1d/python",
    "localization/kalman_filter_2d/python",
    "localization/extended_kalman_filter/python",
    "localization/particle_filter/python",
    "path_tracking/pure_pursuit/python",
    "path_tracking/stanley/python",
    "slam/ekf_slam/python",
):
    sys.path.insert(0, str(ROOT / rel))

from astar import astar, build_demo_map as astar_map  # noqa: E402
from dh_parameters import forward_kinematics_dh, six_dof_puma_table  # noqa: E402
from dijkstra import dijkstra  # noqa: E402
from dynamic_window_approach import DWAConfig, dwa_control  # noqa: E402
from ekf_slam import simulate_ekf_slam  # noqa: E402
from extended_kalman_filter import simulate_ekf  # noqa: E402
from forward_kinematics import forward_kinematics  # noqa: E402
from inverse_kinematics import inverse_kinematics  # noqa: E402
from jacobian_ik_6dof import jacobian_ik_6dof  # noqa: E402
from kalman_filter_1d import simulate_1d_tracking  # noqa: E402
from kalman_filter_2d import simulate_2d_kf  # noqa: E402
from particle_filter import simulate_particle_filter  # noqa: E402
from pid import PIDController  # noqa: E402
from pure_pursuit import simulate_pure_pursuit  # noqa: E402
from rrt import demo_scene as rrt_scene, rrt_plan  # noqa: E402
from rrt_star import rrt_star_plan  # noqa: E402
from stanley import simulate_stanley  # noqa: E402
from transforms_2d import compose_transforms, homogeneous_transform_2d, inverse_transform_2d  # noqa: E402


def _bench_ms(fn: Callable[[], object], repeats: int) -> float:
    """Measure average execution time per call in milliseconds."""
    fn()  # warm-up
    t0 = time.perf_counter()
    for _ in range(repeats):
        fn()
    elapsed = time.perf_counter() - t0
    return (elapsed / repeats) * 1000.0


def run_python_benchmarks(quick: bool = False) -> List[Tuple[str, float]]:
    """Run all Python algorithm benchmarks and return [(name, mean_ms)]."""
    scale = 1 if quick else 5
    gm, start, goal = astar_map()
    s_rrt, g_rrt, obs_rrt = rrt_scene()
    T_tgt = forward_kinematics_dh(six_dof_puma_table([0.4, 0.6, -0.5, 0.3, 0.7, -0.2]))[-1]
    dwa_obs = np.array([[2.2, 2.0], [3.5, 4.5], [5.0, 3.8], [5.8, 6.2]], dtype=float)
    dwa_state = np.array([0.0, 0.0, 0.78, 0.5, 0.0], dtype=float)
    dwa_cfg = DWAConfig()

    def run_transforms() -> None:
        T1 = homogeneous_transform_2d(0.7, 1.0, 2.0)
        T2 = homogeneous_transform_2d(-0.4, 0.5, -1.0)
        compose_transforms(T1, inverse_transform_2d(T2))

    def run_pid() -> None:
        pid = PIDController(2.0, 1.0, 0.5, 0.01)
        x = 0.0
        for _ in range(200):
            u = pid.update(1.0, x)
            x += (-x + u) * 0.01

    cases: List[Tuple[str, Callable[[], object], int]] = [
        ("transforms_2d", run_transforms, 200 * scale),
        ("forward_kinematics_2dof", lambda: forward_kinematics(0.5, 0.7, 1.0, 0.8), 400 * scale),
        ("inverse_kinematics_2dof", lambda: inverse_kinematics(1.2, 0.6, 1.0, 0.8), 400 * scale),
        ("pid_200_steps", run_pid, 20 * scale),
        ("dijkstra_20x20", lambda: dijkstra(gm, start, goal, True), 3 * scale),
        ("astar_20x20", lambda: astar(gm, start, goal, "euclidean", True), 5 * scale),
        ("rrt_scene", lambda: rrt_plan(s_rrt, g_rrt, obs_rrt, max_iter=500, seed=42), 2 * scale),
        ("rrt_star_250", lambda: rrt_star_plan(s_rrt, g_rrt, obs_rrt, max_iter=250, seed=42), 1 * scale),
        ("dwa_step", lambda: dwa_control(dwa_state, (10.0, 10.0), dwa_obs, dwa_cfg), 5 * scale),
        ("kalman_filter_1d_80", lambda: simulate_1d_tracking(n_steps=80, seed=42), 10 * scale),
        ("kalman_filter_2d_80", lambda: simulate_2d_kf(n_steps=80, seed=42), 5 * scale),
        ("ekf_120", lambda: simulate_ekf(n_steps=120, seed=42), 2 * scale),
        ("particle_filter_150p", lambda: simulate_particle_filter(n_steps=40, num_particles=150, seed=42), 2 * scale),
        ("pure_pursuit_path", lambda: simulate_pure_pursuit(max_steps=150), 5 * scale),
        ("stanley_path", lambda: simulate_stanley(max_steps=150), 5 * scale),
        ("dh_parameters_6dof", lambda: forward_kinematics_dh(six_dof_puma_table([0.3] * 6)), 100 * scale),
        ("jacobian_ik_6dof", lambda: jacobian_ik_6dof(T_tgt, [0.1, 0.35, -0.25, 0.0, 0.4, 0.0], max_iter=60), 2 * scale),
        ("ekf_slam_80", lambda: simulate_ekf_slam(n_steps=80, seed=42), 2 * scale),
    ]

    results: List[Tuple[str, float]] = []
    for name, fn, reps in cases:
        ms = _bench_ms(fn, reps)
        results.append((name, ms))
    return results


def _find_cpp_binary() -> Optional[Path]:
    for candidate in (
        ROOT / "build" / "benchmarks" / "cpp" / "cpp_benchmarks",
        ROOT / "build" / "benchmarks" / "cpp" / "cpp_benchmarks.exe",
        ROOT / "build" / "benchmarks" / "cpp" / "Release" / "cpp_benchmarks.exe",
    ):
        if candidate.is_file():
            return candidate
    return None


def main(quick: bool = False, show: bool = True) -> None:
    """Run benchmarks, write results.csv, and save bar chart."""
    py_results = run_python_benchmarks(quick=quick)
    cpp_timings: Dict[str, float] = {}

    cpp_bin = _find_cpp_binary()
    if cpp_bin is not None:
        proc = subprocess.run([str(cpp_bin)], capture_output=True, text=True, check=False)
        if proc.returncode == 0:
            for line in proc.stdout.splitlines():
                if "," in line and not line.startswith("algorithm"):
                    k, v = line.strip().split(",", 1)
                    cpp_timings[k] = float(v)

    csv_path = Path(__file__).resolve().parent / "results.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as fh:
        writer = csv.writer(fh)
        writer.writerow(["algorithm", "python_ms", "cpp_ms", "speedup"])
        for name, py_ms in py_results:
            cpp_ms = cpp_timings.get(name)
            speedup = f"{py_ms / cpp_ms:.2f}x" if cpp_ms and cpp_ms > 0 else "N/A"
            writer.writerow([name, f"{py_ms:.6f}", f"{cpp_ms:.6f}" if cpp_ms else "N/A", speedup])
            print(f"{name:26s} | Python: {py_ms:9.4f} ms | C++: {cpp_ms if cpp_ms else 'N/A'}")

    import matplotlib.pyplot as plt

    names = [r[0] for r in py_results]
    vals = [r[1] for r in py_results]
    fig, ax = plt.subplots(figsize=(10, 6))
    y_pos = np.arange(len(names))
    ax.barh(y_pos, vals, color="steelblue")
    ax.set_yticks(y_pos)
    ax.set_yticklabels(names, fontsize=8.5)
    ax.invert_yaxis()
    ax.set_xscale("log")
    ax.set_xlabel("Mean Time per Call / Episode (ms, log scale)")
    ax.set_title("Robo-Algos — Python Algorithm Benchmarks")
    ax.grid(True, axis="x", alpha=0.3)
    plt.tight_layout()

    asset_path = Path(__file__).resolve().parent / "assets" / "python_benchmarks.png"
    asset_path.parent.mkdir(parents=True, exist_ok=True)
    plt.savefig(asset_path, dpi=150)
    if show:
        plt.show()
    else:
        plt.close(fig)


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description="Run Robotics Benchmarks")
    parser.add_argument("--quick", action="store_true")
    parser.add_argument("--no-show", action="store_true")
    args = parser.parse_args()
    main(quick=args.quick, show=not args.no_show)
