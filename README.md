# Adaptive Path Planning & Collision Avoidance on Indian Roads

A Pygame simulation of an autonomous ego vehicle navigating ten chaotic
Indian road scenarios (highway, urban, market, village), using A* path
planning with dynamic replanning. A Python bridge exposes the same planner to
MATLAB/Simulink; see [README_MATLAB_INTEGRATION.md](README_MATLAB_INTEGRATION.md).

## Setup

```bash
pip install -r requirements.txt   # pygame, numpy, pygltflib
python main2_collision_free.py
```

Optional 3D (`.glb`) models are loaded from the directory in the
`SIM_ASSETS_DIR` environment variable (default `D:\sih\assets`). Missing
models fall back to drawn sprites.

```bash
SIM_ASSETS_DIR=/path/to/assets python main2_collision_free.py
```

## Controls

| Key | Action |
|---|---|
| `1`-`9`, `0` | Load scenario 1-10 |
| `R` | Restart current scenario |
| `P` | Pause |
| `Space` | Toggle autonomous (auto) mode |
| `+` / `-` | Simulation speed |
| `M` | Toggle minimap |
| `F` | Toggle force/debug overlay |
| `Esc` | Quit |

## Layout

- `main2_collision_free.py` - simulation, `PathPlanner` (A*), rendering
- `matlab_bridge.py` - stateless Python API used by MATLAB/Simulink
- `test_*.py` - pytest suite for the bridge, obstacle normalization,
  session lifecycle and ego stepping
- `*.m`, `adaptive_path_planning.slx` - MATLAB demos and Simulink model

## Tests

```bash
pip install -r requirements.txt pytest
SDL_VIDEODRIVER=dummy python -m pytest -q
```
