# Team tools

Test tools for our drone. They live outside `src/swarm_rescue/solutions/`, so
they are never part of a submission zip.

## Setup (once)

```bash
python3.11 -m venv .venv          # 3.10 to 3.12; 3.14 is too new for arcade's pinned dependencies
.venv/bin/pip install --editable .
```

## Score table over many runs: `run_eval.py`

Runs our drone headless (no window) on several maps, zone sets and seeds, in
parallel, and prints one line per run plus an average per configuration.

```bash
# The first-evaluation test: 7 seeds with and without the no-GPS zone (~4 min)
.venv/bin/python team_tools/run_eval.py --maps MapIntermediate01 --zones none,gps --seeds 0-6 --procs 5

# 10-drone maps with every zone type
.venv/bin/python team_tools/run_eval.py --maps MapMedium01,MapMedium02,MapIntermediate02 --zones none,all --seeds 0-2
```

- `--zones`: any of `none`, `gps`, `com`, `kill`, `all`, comma separated.
- `--seeds`: `0-6` or `1,4,9`. The same seed replays the same mission.
- `--debug`: also reports our worst position error against the ground truth.
- Results are also written to `team_tools/results/last_run.csv` (ignored by git).
- Columns: `score` (out of 100), `explo`, `health` (returned), `time` (bonus),
  `t_rescue` (step when everyone was rescued), `dead` (% drones destroyed),
  `errors` (exceptions our control() caught; should stay 0), `steps_s` (speed).
- Running several jobs in parallel slows each one down, so `steps_s` is lower
  than in a real evaluation run.

## Step-by-step trace of one run: `trace_run.py`

Prints every state change of each drone, with our estimated position next to
the true one, heading error, health and map counters.

```bash
.venv/bin/python team_tools/trace_run.py --map MapIntermediate01 --zones gps --seed 5 --every 50
.venv/bin/python team_tools/trace_run.py --map MapIntermediate01 --window   # watch it
```

`trace_run.py` (and `run_eval.py --debug`) set `SWARM_RESCUE_ALLOW_TRUE_STATE=1`
only in their own processes, to measure our errors. The drone code never reads
the ground truth.

## Extra test maps: `test_maps.py`

Maps the drone was never tuned on, so we can check it does not depend on one
layout. `run_eval.py` finds them by name like the official maps.

| Map | What it checks |
|---|---|
| `MapI01MirrorX`, `MapI01MirrorY`, `MapI01MirrorXY` | MapIntermediate01 mirrored left-right, top-bottom, both (last year's final maps were mirrored copies of older ones) |
| `MapSimple01Tall` | last year's Intermediate 1 layout, redrawn from the leaderboard picture |
| `MapSimple02Door` | two rooms joined by a door, person behind a shelf in the no-GPS room |
| `MapSimple03Corridor` | long Z-shaped corridor, rescue center in a tight corner, walking person |
| `MapSimple04Block` | square block in the middle, person walking through the no-GPS half |
| `MapSimple05HomeNoGps` | no-GPS zone moved onto the rescue center |
| `MapProbeStartNoGps` | probe: the drone starts inside the no-GPS zone |

```bash
.venv/bin/python team_tools/run_eval.py --maps MapSimple01Tall,MapSimple02Door,MapSimple03Corridor,MapSimple04Block,MapSimple05HomeNoGps --zones none,gps --seeds 0-2
```

Results on 1 Dec 2026 (3 seeds each, no zone / no-GPS): mirrors 97.2–97.6;
Tall 97.4 / 97.8; Door 98.4 / 97.9; Block 98.4 / 98.0; HomeNoGps 97.7 / 97.7.
Two weaknesses to fix: **Corridor 44.7 / 70.1** (the hand-over fails, and the
drone can be destroyed, when the rescue center sits in a tight corner) and
**ProbeStartNoGps 22.8 with the zone** (starting without GPS breaks the
position estimate).

## Official checks before a submission

```bash
.venv/bin/python -m pytest -q tests/test_participant_api.py

# The organizers' launcher on the Intermediate 1 part of their plan
# (3 rounds without zones, 3 with the no-GPS zone). Keep the screen awake
# on a Mac: the simulator needs a screen even with --headless.
caffeinate -d -i .venv/bin/python src/swarm_rescue/launcher.py --headless --config team_tools/intermediate01_plan.yml --seed 42

./create_zip_submission.sh        # builds team005_<evalstep>.zip; delete solutions/__pycache__ first
```

Without `--headless` the launcher opens a window that reacts to the keyboard
(`Q` ends a round, `E` stops everything, `R` restarts the round), so do not
type while it runs.
