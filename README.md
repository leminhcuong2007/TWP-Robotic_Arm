# PUMA 560 Kinematics

C++ core for PUMA 560 forward kinematics, Jacobian, numerical and analytic inverse
kinematics, and trajectories. Python (NumPy) is used through a pybind11 bridge, and
the Python viewer uses meshcat.

Conventions, units, and the DH table are in [`docs/conventions.md`](docs/conventions.md).

## Requirements

- C++17 compiler (GCC 11 or newer, or Clang)
- Python 3.10 or newer, with `numpy`, `pybind11`, and `meshcat`
- Eigen 3.3 or newer (header-only). Not included in this repo.
- Optional: `roboticstoolbox-python`, for cross-checking

## Quick start

1. Get Eigen and note its path, which is the folder that contains `Eigen/`:

```bash
   export EIGEN_DIR=/path/to/eigen
```

2. Install Python packages:

```bash
   python -m venv .venv
   source .venv/bin/activate        # Windows Git Bash: source .venv/Scripts/activate
   python -m pip install numpy pybind11 meshcat
```

3. Build the bridge module into `bindings_build/`.

   Linux or macOS:

```bash
   mkdir -p bindings_build
   g++ -std=c++17 -O2 -shared -fPIC -Iinclude -isystem "$EIGEN_DIR" \
       $(python -m pybind11 --includes) \
       bindings/module.cpp src/kinematics.cpp src/jacobian.cpp \
       src/ik_numeric.cpp src/ik_analytic.cpp src/trajectory.cpp \
       -o bindings_build/puma_core$(python3-config --extension-suffix)
```

   Windows (MinGW, Git Bash): build a `.pyd` instead. The `-shared -static` flags and
   linking against your Python's `libs` folder are needed. The `pybind11` include path
   comes from `python -c "import pybind11; print(pybind11.get_include())"`.

4. Run the examples from the project root:

```bash
   python examples/01_forward_kinematics.py
   python examples/02_inverse_kinematics.py
   python examples/03_animate_trajectory.py   # opens the meshcat viewer in a browser
```

   On Windows, `python examples/...` finds the modules because each example adds
   `bindings_build/` and `python/` to its own search path.

5. Run the tests (`tests/python/test_bridge.py` needs the module in `bindings_build/`):

```bash
   python tests/python/test_bridge.py
```

## Build the C++ tests

The C++ tests compile directly with `g++`, with no CMake yet:

```bash
g++ -std=c++17 -O2 -Wall -Wextra -Werror -Iinclude -isystem "$EIGEN_DIR" \
    src/kinematics.cpp src/jacobian.cpp src/ik_numeric.cpp src/ik_analytic.cpp \
    src/trajectory.cpp tests/test_kinematics.cpp -o /tmp/test_kinematics
/tmp/test_kinematics
```

Swap in other test files (`test_jacobian.cpp`, `test_ik_numeric.cpp`,
`test_ik_roundtrip.cpp`, `test_ik_special_cases.cpp`, `test_trajectory.cpp`)
as needed.

## Layout
include/puma/ public C++ headers (the API)
src/ C++ implementations
bindings/ pybind11 bridge (module puma_core)
python/puma_sim meshcat viewer and animation helpers
examples/ runnable examples
tests/ C++ and Python tests
tools/ reference generator (numpy-only FK)
docs/ conventions

## Status

- Phase 1 (kinematics and simulation): forward kinematics, Jacobian, numerical and
  analytic IK, quintic joint paths, Cartesian lines, Python bridge, and viewer.
- Phase 2 (obstacles and planning): not started. The `CollisionChecker` interface is in
  place, with `NullChecker` for now.

## Known limitations

- The viewer draws the arm but has no scrub slider. Playback and frame stepping work.
- `CMakeLists.txt` is not written yet. The manual `g++` commands above are the build.
- The bridge was built and tested on Windows with MinGW and Python 3.12. Linux builds
  use the command above and have not been tested yet.
