# OptimalSolversProject

Implementation of exact coordinated motion planning for two robots in obstacle-free planar scenes, built on top of DiscoPygal.

The repository contains two custom solvers:

- `TwoDiscsOptimalSolver.py` for two translating disc robots
- `TwoSquareOptimalSolver.py` for two axis-aligned square robots

It also includes helper geometry modules, arc-aware path support, prepared example scenes, written documentation, and project reports.

## What Is Included

- `TwoDiscsOptimalSolver.py`: exact solver for the two-disc setting
- `TwoSquareOptimalSolver.py`: exact solver for the two-square setting
- `PathWithArcs.py`: path classes with circular-arc support
- `geometry_utils.py`: shared low-level geometry helpers
- `disc_geometry_utils.py`: disc and circle helper routines
- `square_geometry_utils.py`: square helper routines
- `scenes/`: ready-to-run example scenes
- `docs/`: implementation notes and helper-module documentation
- `Analyze Report/`: experiment summary in Markdown and PDF form
- `General Report.pdf`: main project report
- `library_patch/solver_viewer_main.py`: patched DiscoPygal viewer file for arc visualization

## Project Layout

```text
.
|- README.md
|- LICENSE
|- THIRD_PARTY_NOTICES.md
|- TwoDiscsOptimalSolver.py
|- TwoSquareOptimalSolver.py
|- PathWithArcs.py
|- geometry_utils.py
|- disc_geometry_utils.py
|- square_geometry_utils.py
|- General Report.pdf
|- Analyze Report/
|- scenes/
|- docs/
`- library_patch/
```

## Requirements

This repository does not bundle DiscoPygal itself. To run the project, use a Python environment that already has:

- `discopygal`
- `PyQt5`
- `numpy`
- `pandas`

The modules use direct local imports, so the repository's Python files should stay together in the repo root, or that directory should be added to Python's import path.

## GUI Patch For Disc Paths

The disc solver may return paths with circular arcs. DiscoPygal's default solver viewer does not draw that custom arc metadata, so this repository includes a patched viewer file for GUI visualization:

1. Back up your installed `discopygal_tools/solver_viewer/solver_viewer_main.py`.
2. Replace it with `library_patch/solver_viewer_main.py`.

This patch is mainly needed for the disc solver. The square solver does not depend on arc visualization.

## Usage

### Run the disc solver in the GUI

```python
from discopygal.solvers_infra import Scene
from discopygal_tools.solver_viewer import start_gui
from TwoDiscsOptimalSolver import TwoDiscsOptimalSolver

scene = Scene.from_file("path/to/scene.json")
solver = TwoDiscsOptimalSolver()

start_gui(scene, solver)
```

Ready-made disc scenes are available under `scenes/scene_2_disc/`.

### Run the square solver in the GUI

```python
from discopygal.solvers_infra import Scene
from discopygal_tools.solver_viewer import start_gui
from TwoSquareOptimalSolver import TwoSquareOptimalSolver

scene = Scene.from_file("path/to/scene.json")
solver = TwoSquareOptimalSolver()

start_gui(scene, solver)
```

Ready-made square scenes are available under `scenes/scene_2_square/`.

### Solve without the GUI

```python
from discopygal.solvers_infra import Scene
from TwoDiscsOptimalSolver import TwoDiscsOptimalSolver

scene = Scene.from_file("path/to/scene.json")
solver = TwoDiscsOptimalSolver()
solver.load_scene(scene)
paths = solver.solve()
```

The same pattern can be used with `TwoSquareOptimalSolver`.

## Documentation And Reports

- `docs/` contains implementation notes and helper references.
- `Analyze Report/` contains the experiment summary in Markdown and PDF form.
- `General Report.pdf` is the main final project report.

## Public Repo Notes

- The public repository does not bundle the reference paper PDFs.
- `library_patch/solver_viewer_main.py` is adapted from DiscoPygal's MIT-licensed viewer code. See `THIRD_PARTY_NOTICES.md`.
