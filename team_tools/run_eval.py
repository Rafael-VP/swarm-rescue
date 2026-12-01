"""
Team evaluation harness: run our drone headless over many maps, zone
configurations and seeds, in parallel, and print one score table.

Not part of the submission (it lives outside src/swarm_rescue/solutions).

Examples
    .venv/bin/python team_tools/run_eval.py --maps MapIntermediate01 --zones none,gps --seeds 0-9
    .venv/bin/python team_tools/run_eval.py --maps MapMedium01,MapMedium02 --zones all --seeds 0-3 --debug

--debug sets SWARM_RESCUE_ALLOW_TRUE_STATE=1 in the worker processes only, so
the harness can measure our position error against the ground truth. The
drone code itself never reads the ground truth.
"""
import argparse
import csv
import importlib
import multiprocessing as mp
import os
import pkgutil
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))

ZONE_SETS = {
    "none": (),
    "gps": ("NO_GPS_ZONE",),
    "com": ("NO_COM_ZONE",),
    "kill": ("KILL_ZONE",),
    "all": ("NO_COM_ZONE", "NO_GPS_ZONE", "KILL_ZONE"),
}


def find_map_class(name):
    import swarm_rescue.maps as maps_pkg
    for info in pkgutil.iter_modules(maps_pkg.__path__):
        if not info.name.startswith("map_"):
            continue
        mod = importlib.import_module(f"swarm_rescue.maps.{info.name}")
        if hasattr(mod, name):
            return getattr(mod, name)
    # Our own test maps (mirrored variants), kept out of the simulator package.
    sys.path.insert(0, str(ROOT / "team_tools"))
    import test_maps
    if hasattr(test_maps, name):
        return getattr(test_maps, name)
    raise ValueError(f"unknown map {name}")


def parse_seeds(text):
    seeds = []
    for part in text.split(","):
        if "-" in part:
            a, b = part.split("-")
            seeds.extend(range(int(a), int(b) + 1))
        else:
            seeds.append(int(part))
    return seeds


def run_job(job):
    map_name, zone_key, seed, debug, drone_spec = job
    for var in ("OMP_NUM_THREADS", "OPENBLAS_NUM_THREADS", "MKL_NUM_THREADS"):
        os.environ[var] = "1"
    if debug:
        os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"
    import numpy as np
    from swarm_rescue.simulation.elements.sensor_disablers import ZoneType
    from swarm_rescue.simulation.gui_map.gui_sr import GuiSR
    from swarm_rescue.simulation.reporting.score_manager import ScoreManager

    mod_name, cls_name = drone_spec.split(":")
    drone_cls = getattr(importlib.import_module(mod_name), cls_name)

    if debug:
        base = drone_cls

        class DebugDrone(base):
            def control(self):
                cmd = base.control(self)
                try:
                    truth = np.asarray(self.true_position(), dtype=float)
                    err = float(np.linalg.norm(truth - self.loc.pos))
                    self._pose_err = max(getattr(self, "_pose_err", 0.0), err)
                except Exception:
                    pass
                return cmd

        drone_cls = DebugDrone

    zones = tuple(getattr(ZoneType, z) for z in ZONE_SETS[zone_key])
    map_cls = find_map_class(map_name)
    t0 = time.time()
    result = {"map": map_name, "zones": zone_key, "seed": seed}
    try:
        the_map = map_cls(drone_type=drone_cls, zones_config=zones, seed=seed)
        gui = GuiSR(the_map=the_map, draw_interactive=False, headless=True)
        the_map.explored_map.reset()
        crashed = False
        try:
            gui.run()
        except Exception:
            crashed = True
            result["error"] = traceback.format_exc().splitlines()[-1]
        if gui.has_crashed:
            crashed = True
            result["error"] = (gui.error_msg or "").strip().splitlines()[-1:] or ""
        explo = the_map.explored_map.score() * 100.0
        health = the_map.compute_score_health_returned() * 100.0
        sm = ScoreManager(number_drones=the_map.number_drones,
                          max_timestep_limit=the_map.max_timestep_limit,
                          max_walltime_limit=the_map.max_walltime_limit,
                          total_number_wounded_persons=the_map.number_wounded_persons)
        score, rescue_pct, time_score = sm.compute_score(
            gui.rescued_number, explo, health, gui.full_rescue_timestep)
        drones = list(the_map.drones)
        result.update({
            "score": round(score, 1),
            "rescued": f"{gui.rescued_number}/{the_map.number_wounded_persons}",
            "rescue_pct": round(rescue_pct, 1),
            "explo": round(explo, 1),
            "health": round(health, 1),
            "time": round(time_score, 1),
            "t_rescue": gui.full_rescue_timestep,
            "dead": round(gui.percent_drones_destroyed, 0),
            "crashed": crashed,
            "walltime": round(gui.elapsed_walltime, 0),
            "steps_s": round(gui.elapsed_timestep / max(gui.elapsed_walltime, 1e-3), 0),
            "errors": sum(getattr(d, "errors", 0) for d in drones),
            "states": ",".join(sorted({getattr(getattr(d, "state", None), "name", "?") for d in drones})),
        })
        if debug:
            result["pose_err_max"] = round(max(getattr(d, "_pose_err", 0.0) for d in drones), 1)
        try:
            the_map.playground.cleanup()
            the_map.playground.close_window()
        except Exception:
            pass
    except Exception:
        result["crashed"] = True
        result["error"] = traceback.format_exc().splitlines()[-1]
    result["real_s"] = round(time.time() - t0, 0)
    return result


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--maps", default="MapIntermediate01")
    ap.add_argument("--zones", default="none,gps")
    ap.add_argument("--seeds", default="0-4")
    ap.add_argument("--procs", type=int, default=max(1, (os.cpu_count() or 2) - 1))
    ap.add_argument("--drone", default="swarm_rescue.solutions.my_drone_eval:MyDroneEval")
    ap.add_argument("--debug", action="store_true")
    ap.add_argument("--out", default=str(ROOT / "team_tools" / "results" / "last_run.csv"))
    args = ap.parse_args()

    jobs = [(m, z, s, args.debug, args.drone)
            for m in args.maps.split(",")
            for z in args.zones.split(",")
            for s in parse_seeds(args.seeds)]
    ctx = mp.get_context("spawn")
    t0 = time.time()
    with ctx.Pool(processes=min(args.procs, len(jobs)), maxtasksperchild=1) as pool:
        results = pool.map(run_job, jobs, chunksize=1)

    cols = ["map", "zones", "seed", "score", "rescued", "explo", "health", "time",
            "t_rescue", "dead", "crashed", "errors", "steps_s", "walltime", "states"]
    if args.debug:
        cols.append("pose_err_max")
    widths = {c: max(len(c), *(len(str(r.get(c, ""))) for r in results)) for c in cols}
    print("  ".join(c.ljust(widths[c]) for c in cols))
    for r in results:
        print("  ".join(str(r.get(c, "")).ljust(widths[c]) for c in cols))
        if r.get("error"):
            print("    error:", r["error"])

    print("\nAverage by configuration")
    groups = {}
    for r in results:
        groups.setdefault((r["map"], r["zones"]), []).append(r)
    for (m, z), rs in groups.items():
        ok = [r for r in rs if "score" in r]
        if not ok:
            print(f"  {m:24s} {z:5s} all runs failed")
            continue
        mean = lambda k: sum(r[k] for r in ok) / len(ok)
        print(f"  {m:24s} {z:5s} score {mean('score'):5.1f}  rescue {mean('rescue_pct'):5.1f}  "
              f"explo {mean('explo'):5.1f}  health {mean('health'):5.1f}  time {mean('time'):5.1f}  "
              f"crashes {sum(1 for r in rs if r.get('crashed'))}/{len(rs)}")
    print(f"\n{len(jobs)} runs in {time.time() - t0:.0f} s")

    Path(args.out).parent.mkdir(parents=True, exist_ok=True)
    with open(args.out, "w", newline="") as f:
        w = csv.DictWriter(f, fieldnames=cols + ["error", "real_s"], extrasaction="ignore")
        w.writeheader()
        w.writerows(results)


if __name__ == "__main__":
    main()
