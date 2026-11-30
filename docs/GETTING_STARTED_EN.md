# Getting Started Guide — Swarm-Rescue

> [Version française](GETTING_STARTED_FR.md)

This guide summarizes the first tasks to complete, the key files in the repository, and a clear roadmap to start developing your drone swarm for the [Swarm-Rescue](https://emmanuel-battesti.github.io/swarm-rescue-website/) competition.

---

## 1. Mission & Scoring Criteria

You program the autonomous behavior of a fleet of **10 drones** in Python (all running the same class, distinguished by `self.identifier`) to:
1. Explore an unknown environment;
2. Locate and carry wounded persons (static or moving) to the *Rescue Center*;
3. Return the drones safely to the *Return Area* before time runs out.

### Score Breakdown (out of 100)
Defined in [`score_manager.py`](../src/swarm_rescue/simulation/reporting/score_manager.py):
- **50%** — Percentage of wounded persons brought back to the *Rescue Center*
- **20%** — Percentage of the map explored
- **20%** — Remaining health points of drones inside the *Return Area* at the end of the mission
- **10%** — Remaining time bonus (awarded **only** if 100% of wounded persons are rescued **and** > 97% of the map is explored)

### Competition Milestones (2026–2027 Edition)
1. **Intermediate Evaluation 1 (`intermediate01`)** *(submission: 01/12/2026 — review: 08/12/2026)*: **navigation** functions (obstacle avoidance, mapping, rescue loop, *No-GPS* survival).
2. **Intermediate Evaluation 2 (`intermediate02`)** *(submission: 19/01/2027 — review: 26/01/2027)*: swarm **communication and coordination** (*No-Com* and *Kill Zone* handling).
3. **Final Evaluation (`final`)** *(submission: 11/03/2027 — presentation: 18/03/2027)*: fully unknown maps + jury presentation.

---

## 2. Key Files & Where to Work

> **Architecture rule:** all of your code must live **exclusively** inside `src/swarm_rescue/solutions/`. Never modify `src/swarm_rescue/simulation/`.

| File / Folder | Purpose | What to Do |
| --- | --- | --- |
| [`API.md`](../API.md) | Official drone API contract (sensors, actuators, rules) | **Read first** |
| [`README.md`](../README.md) | Overview of the simulator, maps, and launcher | General reference |
| [`INSTALL.md`](../INSTALL.md) | Setup instructions & troubleshooting (Windows OpenGL/shaders) | Setup reference |
| [`src/swarm_rescue/solutions/team_info.yml`](../src/swarm_rescue/solutions/team_info.yml) | Team identity (`team_number`, `team_name`, `team_members`) | **Fill in right away** |
| `src/swarm_rescue/solutions/my_drone_<name>.py` | Your custom drone controller (inherits from `DroneAbstract`) | **Create and develop** |
| [`src/swarm_rescue/solutions/my_drone_eval.py`](../src/swarm_rescue/solutions/my_drone_eval.py) | Entry point loaded by the simulator (`class MyDroneEval(...)`) | **Edit** to inherit from your class |
| [`src/swarm_rescue/launcher.py`](../src/swarm_rescue/launcher.py) | Main evaluation runner | **Run** to test your swarm |
| [`config/my_eval_plan.yml`](../config/my_eval_plan.yml) / [`config/intermediate_eval_plan.yml`](../config/intermediate_eval_plan.yml) | YAML evaluation plans (maps, rounds, special zones) | **Customize** for testing |
| [`pyproject.toml`](../pyproject.toml) | Project Python dependencies | Edit only if you add external libraries |
| [`submission_guidelines.md`](../submission_guidelines.md) | Official packaging & submission rules | **Read before every submission** |

---

## 3. Step-by-Step First Tasks

### Step 1 — Verify Your Setup and Run a Simulation
Activate the virtual environment and launch a first test run:

```powershell
# PowerShell (Windows, using the existing env/ folder)
.\env\Scripts\Activate.ps1
python src/swarm_rescue/launcher.py --config config/default_eval_plan.yml --seed 42
```

```bash
# Linux / macOS / Git Bash (adjust .venv or env depending on your setup)
source .venv/bin/activate
python src/swarm_rescue/launcher.py --config config/default_eval_plan.yml --seed 42
```

- **Useful shortcuts:** `Q` (quit current round), `E` (exit all rounds immediately).
- **Windows troubleshooting (OpenGL shaders):** if the LiDAR sees through walls or the semantic sensor behaves unexpectedly (see [`INSTALL.md`](../INSTALL.md)), disable GPU shaders:
  ```powershell
  $env:SWARM_RESCUE_USE_SHADERS="false"
  python src/swarm_rescue/launcher.py
  ```
- **Fast, reproducible runs (headless mode):** without a window, the simulator is not capped at 30 FPS:
  ```powershell
  python src/swarm_rescue/launcher.py --headless --config config/my_eval_plan.yml --seed 42
  ```

### Step 2 — Configure Team Info and Create Your Drone Skeleton
1. Fill in [`src/swarm_rescue/solutions/team_info.yml`](../src/swarm_rescue/solutions/team_info.yml).
2. Create `src/swarm_rescue/solutions/my_drone_team.py` (using [`my_drone_motionless.py`](../src/swarm_rescue/solutions/my_drone_motionless.py) and the full example in [`API.md`](../API.md) as templates) with a class inheriting from `DroneAbstract` implementing:
   - `control(self)`: called every simulation step (30 Hz), returns `{"forward": ..., "lateral": ..., "rotation": ..., "grasper": ...}`.
   - `define_message_for_all(self)`: returns the payload broadcast to neighbors within 250 px (`RANGE_COMMUNICATION`).
3. Wire your class in [`src/swarm_rescue/solutions/my_drone_eval.py`](../src/swarm_rescue/solutions/my_drone_eval.py):
   ```python
   from swarm_rescue.solutions.my_drone_team import MyDroneTeam

   class MyDroneEval(MyDroneTeam):
       pass
   ```

### Step 3 — Run and Study the Standalone Examples (`examples/`)
Before writing complex algorithms, run the focused example scripts included in the repository:
- **Basics & LiDAR**: [`example_keyboard.py`](../examples/example_keyboard.py), [`example_display_lidar.py`](../examples/example_display_lidar.py)
- **Detection & rescue**: [`example_semantic_sensor.py`](../examples/example_semantic_sensor.py), [`example_moving_wounded.py`](../examples/example_moving_wounded.py)
- **Control & mapping**: [`example_pid_rotation.py`](../examples/example_pid_rotation.py), [`example_pid_translation.py`](../examples/example_pid_translation.py), [`example_mapping.py`](../examples/example_mapping.py)
- **Special zones & return area**: [`example_disablers.py`](../examples/example_disablers.py), [`example_gps_disablers.py`](../examples/example_gps_disablers.py), [`example_com_disabler.py`](../examples/example_com_disabler.py), [`example_return_area.py`](../examples/example_return_area.py)
- **Inter-drone communication**: [`my_drone_lidar_communication.py`](../src/swarm_rescue/solutions/my_drone_lidar_communication.py)
- **Headless benchmark**: [`example_headless.py`](../examples/example_headless.py)

### Step 4 — Recommended Technical Roadmap

#### Phase 1 — Single-Drone Navigation & Rescue (Target: `intermediate01`)
- **Obstacle avoidance** using `lidar_values()` to prevent collisions and preserve health points.
- **Robust pose estimation**: GPS (`measured_gps_position()`) + compass (`measured_compass_angle()`), with **odometry dead-reckoning fallback** (`odometer_values()`) whenever GPS returns `None` (*No-GPS Zone*).
- **Mapping**: build an occupancy grid and implement frontier-based exploration.
- **Path planning & tracking**: A* / Dijkstra over the occupancy grid + PID controller to follow waypoints.
- **Mission state machine**:
  `EXPLORE` → `APPROACH WOUNDED` → `GRASP (grasper=1)` → `RETURN TO RESCUE CENTER` → `RELEASE (grasper=0)` → `RETURN TO RETURN AREA` (`is_inside_return_area`) before the time limit.

#### Phase 2 — Swarm Coordination & Robustness (Targets: `intermediate02` & `final`)
- **Information sharing** via `define_message_for_all()` and `self.communicator.received_messages` (map merging, wounded locations, claimed targets, explored areas).
- **Task allocation** so multiple drones do not chase the same wounded person or explore the same corridor.
- **Failure handling**: graceful degradation in *No-Com Zones*, *Kill Zone* detection/avoidance (tracking lost neighbors), handling moving wounded persons and wrecks.

---

## 4. Golden Rules & Common Pitfalls

- **Never use ground truth:** calling `true_position()`, `true_angle()`, `true_velocity()` (or `.position`/`.angle`) inside `control()` or `define_message_for_all()` raises `TrueStateAccessError`.
- **Always handle `None` from sensors:** every sensor can be disabled by a special zone. Always guard reads with `if val is None:`.
- **Respect command bounds:** `forward`, `lateral`, and `rotation` must be within `[-1.0, 1.0]` and `grasper` must be `0` or `1`, otherwise an exception aborts the round.
- **The semantic sensor does not see walls:** always use the LiDAR for wall detection and obstacle avoidance.
- **Watch the walltime limit:** if `control()` is too CPU-heavy (e.g., recomputing A* every step on a very fine grid), the run will terminate on walltime before reaching the maximum timesteps.

---

## 5. Pre-Submission Checklist

Follow [`submission_guidelines.md`](../submission_guidelines.md) and verify:
1. No forbidden ground-truth (`true_*`) calls anywhere in controller logic.
2. Debug `print(...)` statements and windows (OpenCV / matplotlib) are disabled.
3. No crashes or infinite loops in special zones (*No-GPS*, *No-Com*, *Kill Zone*).
4. Runs cleanly in `--headless` mode and on a fresh checkout with no edits outside `solutions/`.
5. Archive named `teamXXX_evalstep.zip` (built on Linux via [`create_zip_submission.sh`](../create_zip_submission.sh) or manually) containing **only** the contents of `src/swarm_rescue/solutions/`, `team_info.yml`, and `pyproject.toml` (never `.venv` / `env`).
