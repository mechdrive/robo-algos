# Contributing to Robo-Algos (`robo-algos`)

Thank you for your interest in contributing to **Robo-Algos** (`robo-algos`)! Whether you are adding a new robotics algorithm, improving mathematical derivations, writing C++ tests, or fixing a typo, your contributions are welcome.

Please check the **Algorithm Status Table** in the main [README.md](README.md#algorithm-status) to see which algorithms are already implemented and which ones are open for contribution.

---

## Standard Algorithm Folder Template

Every algorithm lives in its own directory (e.g., `<category>/<algorithm_name>/`, such as `kinematics/forward_kinematics_2dof/`) and follows a consistent structure:

```text
<algorithm_name>/
├── README.md        # Overview, intuition, API summary, and usage examples
├── THEORY.md        # Step-by-step mathematical derivations, equations, and complexity analysis
├── python/          # Clean Python implementation, visualization/demo scripts, and pytest unit tests
├── cpp/             # C++17 implementation (header/source) and GoogleTest unit tests
└── assets/          # Diagrams, plots, or animations illustrating algorithm behavior
```

> **Note:** Generated `.gif` files are ignored by `.gitignore` by default unless explicitly tracked for documentation. Keep assets lightweight and reproducible from scripts.

---

## Coding Standards & Conventions

### General & Physics Conventions
- **SI Units:** Always use standard SI units (`m`, `m/s`, `rad`, `rad/s`, `kg`, `s`, `N·m`) across all implementations, docstrings, and tests.
- **Angles:** Always represent angles in **radians** internally (wrap to $[-\pi, \pi]$ where appropriate).
- **Reproducibility:** Use **fixed random seeds** (e.g., `np.random.default_rng(42)` in Python, `std::mt19937(42)` in C++) in all stochastic algorithms, demos, and tests.

### Python
- Follow **PEP 8** formatting (`black` for formatting, `ruff` for linting).
- Use **type hints** on all function signatures and public class attributes.
- Write clear NumPy-style or Google-style docstrings explaining parameters, return values, and units.
- Write thorough unit tests using `pytest` covering nominal cases, edge cases, and analytical invariants.

### C++
- Target **C++17** (`-std=c++17`).
- Use **Eigen** for linear algebra (vectors, matrices, transforms) where appropriate, while keeping core control/estimation loops clean and **embedded-friendly** (avoid unnecessary dynamic allocations in hot loops).
- Enforce **`const`-correctness** on parameters, methods, and local variables where applicable.
- Write unit tests using **GoogleTest** (`gtest`) and register them with CTest via `CMakeLists.txt`.

---

## How to Submit a Pull Request

1. **Check the Status Table:** Review the [Algorithm Status Table](README.md#algorithm-status) in `README.md` and open issues to avoid duplicate work.
2. **Fork & Branch:** Fork the repository and create a descriptive feature branch from `main`:
   ```bash
   git checkout -b feat/astar-planner
   ```
3. **Implement & Document:** Follow the standard folder template (`README.md`, `THEORY.md`, `python/`, `cpp/`, `assets/`).
4. **Verify Locally:** Ensure all linters, formatters, and test suites pass before pushing:
   ```bash
   # Python checks
   ruff check .
   black --check .
   pytest -v

   # C++ build & tests
   cmake -B build -S .
   cmake --build build
   ctest --test-dir build --verbose
   ```
5. **Update Tracking Files:** Update the Algorithm Status Table in `README.md` and add an entry under `[Unreleased]` in `CHANGELOG.md`.
6. **Open a Pull Request:** Push your branch and open a PR against `main` with a clear summary of your changes, verification results, and any relevant plots/screenshots.
