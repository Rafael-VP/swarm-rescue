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

## Official checks before a submission

```bash
.venv/bin/python -m pytest -q tests/test_participant_api.py
./create_zip_submission.sh        # builds team005_<evalstep>.zip
```
