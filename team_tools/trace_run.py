"""
Run one map headless and print our drones' state changes, with the true
position beside the estimate. Debug tool, not part of the submission.

    .venv/bin/python team_tools/trace_run.py --map MapIntermediate01 --zones gps --seed 0
"""
import argparse
import os
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "src"))
sys.path.insert(0, str(ROOT / "team_tools"))
os.environ["SWARM_RESCUE_ALLOW_TRUE_STATE"] = "1"

import numpy as np  # noqa: E402

from run_eval import ZONE_SETS, find_map_class  # noqa: E402
from swarm_rescue.simulation.elements.sensor_disablers import ZoneType  # noqa: E402
from swarm_rescue.simulation.gui_map.gui_sr import GuiSR  # noqa: E402
from swarm_rescue.solutions.my_drone_eval import MyDroneEval  # noqa: E402


class TraceDrone(MyDroneEval):
    EVERY = 100

    def control(self):
        prev = self.state
        cmd = super().control()
        step = self.elapsed_timestep
        truth = np.asarray(self.true_position(), dtype=float)
        err = float(np.linalg.norm(truth - self.loc.pos))
        aerr = float(np.degrees((self.true_angle() - self.loc.theta + np.pi) % (2 * np.pi) - np.pi))
        hp_drop = getattr(self, "_last_hp", 40) != self.drone_health
        self._last_hp = self.drone_health
        if self.state != prev or step % self.EVERY == 0 or hp_drop:
            front = int(self.grid.frontier().sum())
            print(f"[d{self.identifier}] step {step:5d} {prev.name:>13s} -> {self.state.name:<13s} "
                  f"est=({self.loc.x:7.1f},{self.loc.y:7.1f}) true=({truth[0]:7.1f},{truth[1]:7.1f}) "
                  f"err={err:5.1f} aerr={aerr:6.1f} gps={'y' if self.loc.has_gps else 'n'} frontier={front} "
                  f"wounded={len(self.wounded)} rc={len(self.rc_points)} path={len(self.path)} "
                  f"done={self.explore_done} hp={self.drone_health} err#={self.errors}")
        return cmd


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--map", default="MapIntermediate01")
    ap.add_argument("--zones", default="none")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--every", type=int, default=100)
    ap.add_argument("--window", action="store_true", help="show the simulation window")
    args = ap.parse_args()
    TraceDrone.EVERY = args.every
    zones = tuple(getattr(ZoneType, z) for z in ZONE_SETS[args.zones])
    the_map = find_map_class(args.map)(drone_type=TraceDrone, zones_config=zones, seed=args.seed)
    gui = GuiSR(the_map=the_map, draw_interactive=False, headless=not args.window)
    the_map.explored_map.reset()
    gui.run()
    print("rescued", gui.rescued_number, "explo", round(the_map.explored_map.score() * 100, 1),
          "health", round(the_map.compute_score_health_returned() * 100, 1),
          "t_rescue", gui.full_rescue_timestep, "crashed", gui.has_crashed)
    if gui.has_crashed:
        print(gui.error_msg)


if __name__ == "__main__":
    main()
