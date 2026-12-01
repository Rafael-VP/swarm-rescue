"""
Extra test maps, to check the drone does not depend on one layout. Debug tool,
not part of the submission.

Mirrored copies of MapIntermediate01 (the organizers built last year's final
maps 2 and 3 by mirroring older maps):

    MapI01MirrorX   left <-> right
    MapI01MirrorY   top <-> bottom
    MapI01MirrorXY  both (a half-turn)

Simple one-drone maps in the style of the first evaluation ("a simple map with
only one area without GPS"):

    MapSimple01Tall      last year's Intermediate 1 layout, redrawn from the
                         leaderboard picture: tall map, two shelves, person at
                         the top in the no-GPS half, home at the bottom
    MapSimple02Door      two rooms joined by a door; person behind a shelf in
                         the no-GPS room
    MapSimple03Corridor  Z-shaped route through a long 120 px corridor; person
                         walking at the far end, in the no-GPS zone
    MapSimple04Block     square block in the middle; person walking along the
                         bottom, which is the no-GPS half
    MapSimple05HomeNoGps MapIntermediate01's walls, but the no-GPS zone covers
                         home and the rescue center instead of the person

Every map adds its no-GPS zone only with the NO_GPS_ZONE configuration, like the
official maps, so `--zones none,gps` runs both versions:

    .venv/bin/python team_tools/run_eval.py --maps MapSimple01Tall,MapSimple02Door,MapSimple03Corridor,MapSimple04Block,MapSimple05HomeNoGps --zones none,gps --seeds 0-2
"""
import math
from typing import List, Optional, Type

import numpy as np

import swarm_rescue.maps.walls_intermediate_map_1 as walls_module
from swarm_rescue.simulation.drone.drone_abstract import DroneAbstract
from swarm_rescue.simulation.elements.normal_wall import NormalWall
from swarm_rescue.simulation.elements.rescue_center import RescueCenter
from swarm_rescue.simulation.elements.return_area import ReturnArea
from swarm_rescue.simulation.elements.sensor_disablers import ZoneType, NoGpsZone
from swarm_rescue.simulation.elements.wounded_person import WoundedPerson
from swarm_rescue.simulation.gui_map.closed_playground import ClosedPlayground
from swarm_rescue.simulation.gui_map.map_abstract import MapAbstract
from swarm_rescue.simulation.reporting.evaluation import ZonesConfig
from swarm_rescue.simulation.utils.misc_data import MiscData
from swarm_rescue.simulation.utils.pose import Pose


def _intermediate01_walls():
    """Start and end points of MapIntermediate01's walls, read from its wall file."""
    found = []

    class Recorder:
        def __init__(self, pos_start, pos_end, **_):
            found.append((tuple(pos_start), tuple(pos_end)))
            self.wall_coordinates = None

    class NoPlayground:
        def add(self, *_):
            pass

    real = walls_module.NormalWall
    walls_module.NormalWall = Recorder
    try:
        walls_module.add_walls(NoPlayground())
    finally:
        walls_module.NormalWall = real
    return found


def _box(x0, y0, x1, y1):
    """The four walls of a rectangle."""
    return [((x0, y0), (x1, y0)), ((x1, y0), (x1, y1)), ((x1, y1), (x0, y1)), ((x0, y1), (x0, y0))]


class _OneDroneMap(MapAbstract):
    """One drone, one wounded person, one no-GPS zone, 2700 steps, 270 s."""
    SIZE = (800, 500)
    WALLS: list = []
    RETURN_AREA = ((295, 100), (200, 120))      # (center, size)
    RESCUE_CENTER = ((295, 205), (200, 80))
    NO_GPS = ((-190, 0), (400, 500))
    PERSON = (-310, -180)
    PERSON_PATH: list = []
    START = (295, 118)

    def walls(self):
        return self.WALLS

    def __init__(self,
                 drone_type: Type[DroneAbstract],
                 zones_config: ZonesConfig = (),
                 use_shaders: Optional[bool] = None,
                 seed: Optional[int] = None):
        super().__init__(drone_type, zones_config, seed=seed)
        self._max_timestep_limit = 2700
        self._max_walltime_limit = 270
        self._size_area = self.SIZE

        self._return_area = ReturnArea(size=self.RETURN_AREA[1])
        self._return_area_pos = (self.RETURN_AREA[0], 0)
        self._rescue_center = RescueCenter(size=self.RESCUE_CENTER[1])
        self._rescue_center_pos = (self.RESCUE_CENTER[0], 0)
        self._no_gps_zone = NoGpsZone(size=self.NO_GPS[1])
        self._no_gps_zone_pos = (self.NO_GPS[0], 0)

        self._wounded_persons_pos = [self.PERSON]
        self._wounded_persons_path = [list(self.PERSON_PATH)]
        self._number_wounded_persons = 1
        self._wounded_persons: List[WoundedPerson] = []

        orient = self._rng.uniform(-math.pi, math.pi)
        self._drones_pos = [(self.START, orient)]
        self._number_drones = 1
        self._drones: List[DroneAbstract] = []

        self._playground = ClosedPlayground(size=self._size_area, use_shaders=use_shaders, seed=self._seed)
        self._playground.add(self._return_area, self._return_area_pos)
        self._playground.add(self._rescue_center, self._rescue_center_pos)
        for start, end in self.walls():
            wall = NormalWall(pos_start=start, pos_end=end)
            self._playground.add(wall, wall.wall_coordinates)
        if ZoneType.NO_GPS_ZONE in self._zones_config:
            self._playground.add(self._no_gps_zone, self._no_gps_zone_pos)

        for i in range(self._number_wounded_persons):
            person = WoundedPerson(rescue_center=self._rescue_center)
            self._wounded_persons.append(person)
            init_pos = (self._wounded_persons_pos[i], 0)
            self._playground.add(person, init_pos)
            if self._wounded_persons_path[i]:
                person.add_pose_to_path(Pose(np.array(init_pos[0])))
                for pt in self._wounded_persons_path[i]:
                    person.add_pose_to_path(Pose(np.array(list(pt))))

        misc_data = MiscData(size_area=self._size_area, number_drones=self._number_drones,
                             max_timestep_limit=self._max_timestep_limit,
                             max_walltime_limit=self._max_walltime_limit)
        for i in range(self._number_drones):
            drone = drone_type(identifier=i, misc_data=misc_data)
            self._drones.append(drone)
            self._playground.add(drone, self._drones_pos[i])


# --------------------------------------------------------------------------- #
# Mirrored copies of MapIntermediate01
# --------------------------------------------------------------------------- #
class _MirroredI01(_OneDroneMap):
    SX = 1
    SY = 1

    def _f(self, p):
        return (self.SX * p[0], self.SY * p[1])

    def walls(self):
        return [(self._f(a), self._f(b)) for a, b in _intermediate01_walls()]

    def __init__(self, *args, **kwargs):
        f = self._f
        self.RETURN_AREA = (f((295, 100)), (200, 120))
        self.RESCUE_CENTER = (f((295, 205)), (200, 80))
        self.NO_GPS = (f((-190, 0)), (400, 500))
        self.PERSON = f((-310, -180))
        self.PERSON_PATH = [f((-260, -170)), f((-360, -190))]
        self.START = f((295, 118))
        super().__init__(*args, **kwargs)


class MapI01MirrorX(_MirroredI01):
    SX, SY = -1, 1


class MapI01MirrorY(_MirroredI01):
    SX, SY = 1, -1


class MapI01MirrorXY(_MirroredI01):
    SX, SY = -1, -1


# --------------------------------------------------------------------------- #
# Simple maps in the style of the first evaluation
# --------------------------------------------------------------------------- #
class MapSimple01Tall(_OneDroneMap):
    # Redrawn from the 2025-26 leaderboard picture of the Intermediate 1 map.
    SIZE = (500, 800)
    WALLS = [((-250, 232), (90, 232)),
             ((-95, -8), (250, -8))]
    NO_GPS = ((0, 196), (500, 408))
    PERSON = (-195, 355)
    RETURN_AREA = ((102, -300), (125, 200))
    RESCUE_CENTER = ((207, -300), (85, 200))
    START = (115, -296)


class MapSimple02Door(_OneDroneMap):
    SIZE = (800, 500)
    WALLS = [((-50, 250), (-50, 60)),        # middle wall, door between y=-50 and y=60
             ((-50, -50), (-50, -250)),
             ((-400, 0), (-200, 0))]         # shelf in the left room
    NO_GPS = ((-225, 0), (350, 500))
    PERSON = (-320, 160)
    RESCUE_CENTER = ((340, 200), (120, 100))
    RETURN_AREA = ((340, 90), (120, 120))
    START = (340, 90)


class MapSimple03Corridor(_OneDroneMap):
    SIZE = (900, 500)
    WALLS = [((-450, 60), (250, 60)),        # top band opens to the corridor on the right
             ((-300, -60), (450, -60))]      # corridor opens to the bottom band on the left
    NO_GPS = ((225, -155), (450, 190))
    PERSON = (370, -180)
    PERSON_PATH = [(300, -175), (400, -200)]
    RESCUE_CENTER = ((-410, 160), (80, 160))
    RETURN_AREA = ((-300, 160), (140, 160))
    START = (-300, 160)


class MapSimple04Block(_OneDroneMap):
    SIZE = (800, 600)
    WALLS = _box(-100, -100, 100, 100) + [((250, -300), (250, -80))]
    NO_GPS = ((0, -150), (800, 300))
    PERSON = (-300, -220)
    PERSON_PATH = [(-100, -220), (100, -230)]
    RESCUE_CENTER = ((330, 250), (140, 100))
    RETURN_AREA = ((330, 140), (140, 120))
    START = (330, 140)


class MapSimple05HomeNoGps(_OneDroneMap):
    # MapIntermediate01's walls and positions; only the no-GPS zone moves, onto
    # the rescue center and the strip above home (the start keeps its GPS), so
    # the hand-over happens blind.
    NO_GPS = ((150, 200), (500, 100))
    PERSON_PATH = [(-260, -170), (-360, -190)]

    def walls(self):
        return _intermediate01_walls()


class MapProbeStartNoGps(MapSimple05HomeNoGps):
    # Not one of the five: a probe for a drone that starts inside the no-GPS zone.
    NO_GPS = ((200, 0), (400, 500))
