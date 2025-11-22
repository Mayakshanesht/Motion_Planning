# 🚗 Autonomous Highway Motion Planning Project

This project recreates your Colab notebook as a local, production-grade project with a Gradio web app and modular Python package.

## Repository and Quick Start

Clone (placeholder repo) and run locally.

```bash
# Clone
git clone https://github.com/your-org/motion_planning_project.git
cd motion_planning_project

# Create and activate venv (WSL/Linux/macOS)
python3 -m venv .venv
source .venv/bin/activate

# Or on Windows PowerShell
python -m venv .venv
.\.venv\Scripts\Activate.ps1

# Install and run
pip install -r requirements.txt
python app/gradio_ui.py
```

Outputs will be written to `outputs/`:
- GIF: `outputs/highway_sim.gif`
- CSV: `outputs/ego_trajectory.csv`
- Last-frame PNG written by the app.

## Feature Parity with Notebook

Everything implemented from the notebook stack is included here:
- Map & Routing: straight 3-lane lanelet map, A* route, desired-lane profile.
- Behavior FSM: CRUISE, FOLLOW, STOP, ACCELERATE, LC_LEFT, LC_RIGHT with lane-change lock.
- Local Planner: Frenet lattice (quintic lateral), time horizons, jerk + collision + route costs.
- Dynamics: simplified dynamic bicycle model with Stanley steering for ego.
- Traffic: IDM for non-ego vehicles with gap keeping and overlap prevention.
- Collision: oriented rectangle SAT geometry (no false side-by-side collisions).
- Visualization: dual-panel view, candidates in gray, best in green, vehicles drawn as rectangles.
- App/Outputs: Gradio UI, GIF animation, CSV trajectory, debug info.

## Project Structure

```
motion_planning_project/
├── notebooks/
│   ├── Motion_Planning_Project_2.ipynb
│   └── Motion_Planning_Interactive.ipynb
├── src/
│   ├── lanelet_map.py
│   ├── global_planner.py
│   ├── behavior_planner.py
│   ├── local_planner.py
│   ├── dynamic_bicycle_model.py
│   ├── collision.py
│   ├── vehicles.py
│   ├── visualization.py
│   ├── simulation.py
│   └── utils.py
├── app/
│   └── gradio_ui.py
├── tests/
│   ├── test_global_planner.py
│   ├── test_behavior_planner.py
│   ├── test_local_planner.py
│   ├── test_collision.py
│   └── test_dynamics.py
├── outputs/  (generated GIF/CSV)
├── requirements.txt
└── README.md
```

## Requirements (exact versions)
- numpy==1.26.4
- matplotlib==3.8.0
- gradio==4.29.0
- shapely==2.0.2
- scipy==1.12.0
- networkx==3.2.1
- pandas==2.2.1
- ipykernel==6.29.0

## Run Locally (WSL or Windows PowerShell)
- WSL
  - `cd /mnt/c/Users/chinm/Documents/Mayur/projects/bootcamps/motion_planning_project_2/motion_planning_project`
  - `python3 -m venv .venv`
  - `source .venv/bin/activate`
  - `pip install -r requirements.txt`
  - `python app/gradio_ui.py`
- Windows PowerShell
  - `cd C:\Users\chinm\Documents\Mayur\projects\bootcamps\motion_planning_project_2\motion_planning_project`
  - `python -m venv .venv`
  - `.\.venv\Scripts\Activate.ps1`
  - `pip install -r requirements.txt`
  - `python app\gradio_ui.py`

## What the App Returns
- Last global view image (PNG)
- GIF animation at `outputs/highway_sim.gif`
- CSV trajectory at `outputs/ego_trajectory.csv`
- Debug JSON (route length, final state, steps)

## Notes
- Place your uploaded notebook at `notebooks/Motion_Planning_Project_2.ipynb`.
- The Interactive notebook runs a full sim using the local modules and saves a GIF.
