"""Rule of social_lidar_movers: LiDAR may only add people where the camera cannot see. No ROS graph needed."""

from pathlib import Path
import sys
from types import SimpleNamespace as Obj
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from movers import SECOND, Background, Movers, in_view

ROBOT = (0.0, 0.0, 0.0)


def walker(x, y, vx=0.0, vy=1.0, **changes):
    return Obj(**{**dict(id=7, position=Obj(x=x, y=y), velocity=Obj(x=vx, y=vy), tracking_state=1, motion_state=2,
                         radius=0.25, lidar_hits=12), **changes})


class MoversTests(unittest.TestCase):
    def chosen(self, obj, robot=ROBOT, scans=()):
        movers = Movers()
        for ns, xy in scans:
            movers.scan(ns, xy)
        return movers.select(20 * SECOND, [obj], robot)

    def test_camera_decides_inside_its_view(self):
        self.assertEqual(self.chosen(walker(2, 0)), set())
        self.assertEqual(self.chosen(walker(0, 2)), {7})
        self.assertEqual(self.chosen(walker(-2, 0)), {7})
        self.assertEqual(self.chosen(walker(0, 2), (0, 0, np.pi / 2)), set())  # the robot turned towards it
        self.assertTrue(in_view((3, 1), ROBOT))
        self.assertFalse(in_view((0.6, 0), ROBOT))  # too close for depth

    def test_only_what_walks_like_a_person(self):
        for changes in (dict(tracking_state=0), dict(motion_state=0), dict(motion_state=1), dict(radius=0.6),
                        dict(lidar_hits=3), dict(velocity=Obj(x=0.0, y=0.1)), dict(velocity=Obj(x=0.0, y=3.0)),
                        dict(position=Obj(x=0.0, y=6.0)), dict(position=Obj(x=float("nan"), y=2.0))):
            self.assertEqual(self.chosen(walker(0, 2, **changes)), set(), changes)

    def test_walls_that_seem_to_move_are_background(self):
        wall = np.column_stack([np.linspace(-1, 1, 81), np.full(81, 2.0)])
        scans = [(k * SECOND // 10, wall) for k in range(100, 180)]
        self.assertEqual(self.chosen(walker(0, 2), scans=scans), set())
        self.assertEqual(self.chosen(walker(0, 1.5), scans=scans), {7})

    def test_accepted_walker_is_kept_for_one_second(self):
        movers, stopped = Movers(), walker(0, 2, velocity=Obj(x=0.0, y=0.1))
        self.assertEqual(movers.select(0, [walker(0, 2)], ROBOT), {7})
        self.assertEqual(movers.select(SECOND, [stopped], ROBOT), {7})
        self.assertEqual(movers.select(SECOND + 1, [stopped], ROBOT), set())

    def test_background_forgets(self):
        background = Background()
        background.add(0, np.array([[1.0, 1.0]]))
        background.advance(SECOND // 2)
        self.assertEqual(background.hits((1, 1)), 0)  # too new, may be the walker itself
        background.advance(2 * SECOND)
        self.assertEqual((background.hits((1.05, 1)), background.hits((1.5, 1))), (1, 0))
        background.advance(16 * SECOND)
        self.assertEqual(int(background.count.sum()), 0)


if __name__ == "__main__":
    unittest.main()
