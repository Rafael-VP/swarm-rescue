"""Windows HiDPI-safe entry point for Swarm-Rescue.

On Windows with display scaling > 100% (e.g., 125% or 150%), Arcade 3.3.3 sets
``pyglet.options.dpi_scaling = "stretch"``, which causes ``Playground``'s hidden
1x1 Arcade window to report a logical size of ``(0, 0)`` and crash with
``ZeroDivisionError`` inside ``Mat4.orthogonal_projection``.

Setting ``pyglet.options.dpi_scaling = "real"`` right after importing ``arcade``
fixes the crash without modifying any file in ``src/swarm_rescue/simulation/``.

Usage:
    python run_launcher.py
    python run_launcher.py --headless --config config/my_eval_plan.yml --seed 42
    python run_launcher.py examples/example_keyboard.py
"""
import runpy
import sys

import arcade  # noqa: F401
import pyglet

pyglet.options.dpi_scaling = "real"


def main() -> None:
    target = "src/swarm_rescue/launcher.py"
    if len(sys.argv) > 1 and sys.argv[1].endswith(".py"):
        target = sys.argv.pop(1)

    sys.argv[0] = target
    runpy.run_path(target, run_name="__main__")


if __name__ == "__main__":
    main()
