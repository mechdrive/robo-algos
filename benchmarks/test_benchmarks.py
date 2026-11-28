"""Unit test verifying benchmark suite executes cleanly."""

from pathlib import Path
import sys

sys.path.insert(0, str(Path(__file__).resolve().parent))

from run_benchmarks import run_python_benchmarks  # noqa: E402


def test_python_benchmarks_produce_positive_timings() -> None:
    """Quick benchmark pass executes all 18 algorithm benchmarks without error."""
    results = run_python_benchmarks(quick=True)
    assert len(results) == 18
    for name, ms in results:
        assert isinstance(name, str) and len(name) > 0
        assert ms > 0.0
