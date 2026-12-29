"""Rule of social_memory: people out of sight stay where their forecast says, until the LiDAR sees through that place."""

import sys
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from memory import FRESH_NS, Memory, later, later_spread  # noqa: E402
from tracking import FusedHistories, FusedPerson  # noqa: E402

S, T0 = 10**9, 100 * 10**9
BEARINGS = np.linspace(-np.pi, np.pi, 720, endpoint=False)


def person(key, xy, t, v=(1.0, 0.0)):
    return FusedPerson(id=key, xy=tuple(xy), velocity=v, covariance=tuple(np.diag([.01, .01, .04, .04]).ravel()),
                       tracking_state=1, lidar_stamp=t, camera_stamp=None)


def message(key, xy, v=(1.0, 0.0), joint=True):
    """Forecast of somebody who goes straight on, one deviation growing from 0.1 to 0.6 m."""
    t = np.arange(49) * .1
    mean = np.asarray(xy) + t[:, None] * np.asarray(v)
    var = (.1 + .1 * t)**2
    side = np.linspace(-.5, .5, 20)[:, None] * np.arange(13) * .4 * .2  # scenarios fan out
    x, y = mean[::4, 0] + 0 * side, mean[::4, 1] + side
    return SimpleNamespace(id=key, standing=bool(np.hypot(*v) < .15), mean_x=mean[:, 0], mean_y=mean[:, 1], cov_xx=var, cov_xy=0 * var, cov_yy=var,
                           scenario_x=x.ravel() if joint else [], scenario_y=y.ravel() if joint else [])


class Drive:
    """A robot at the origin, one frame every 100 ms, as SocialForecast.process() calls the memory."""

    def __init__(self, keep_s=2.5, joint=True):
        self.memory, self.tracker, self.joint, self.k = Memory(round(keep_s * S)), FusedHistories(), joint, 0

    def step(self, people, wall=None, far=np.inf, v=(1., 0.)):
        """people: ID -> xy, all walking with v. wall: (from, to, distance) in rad and m. Returns ID -> expected position of those unseen."""
        t = T0 + self.k * S // 10
        self.k += 1
        ranges = np.full(720, far)
        if wall:
            ranges[(BEARINGS >= wall[0]) & (BEARINGS <= wall[1])] = wall[2]
        self.memory.scan(t, (0, 0), BEARINGS, ranges)
        seen = self.memory.back(t, [person(k, xy, t) for k, xy in people.items()], self.tracker)
        ready, warm = self.tracker.step(t, np.zeros(2), seen)
        present = warm | {k: h[-1] for k, h in ready.items()}
        self.ready = ready
        self.memory.learn(t, [message(int(k), xy, v, self.joint) for k, xy in present.items()], self.tracker)
        return {k: v.mean[0] for k, v in self.memory.missing(t, np.zeros(2), present, self.tracker).items()}


WALL = (-.6, .9, 1.0)  # in front of everything ahead


def walk(k):
    return np.array([-1 + .1 * k, 2.0])


class MemoryTest(unittest.TestCase):
    def hidden(self, drive, frames, wall=(0, np.pi, 1.0), before=12):
        for k in range(before):
            self.assertEqual(drive.step({4: walk(k)}), {})
        return [drive.step({}, wall) for _ in range(frames)]

    def test_kept_behind_a_wall_where_the_forecast_says(self):
        for joint in (True, False):
            gone = self.hidden(Drive(joint=joint), 28)
            for i in range(25):
                np.testing.assert_allclose(gone[i]["4"], walk(12 + i), atol=1e-6)
            self.assertEqual(gone[25:], [{}] * 3)  # 2.5 s after the last measurement

    def test_forgotten_when_the_lidar_sees_through_the_place(self):
        gone = self.hidden(Drive(), 12, wall=None)
        self.assertLessEqual(sum(bool(g) for g in gone), 1)

    def test_a_scan_without_answer_about_the_place_forgets_nobody(self):
        drive = Drive()
        self.hidden(drive, 8)
        drive.memory.view = None
        t = T0 + drive.k * S // 10
        self.assertIn("4", drive.memory.missing(t, np.zeros(2), {}, drive.tracker))

    def test_back_under_a_new_id_with_the_old_id_and_history(self):
        drive = Drive()
        self.hidden(drive, 15)
        self.assertEqual(drive.step({9: walk(27) + [.2, .1]}), {})
        self.assertEqual(list(drive.ready), ["4"])  # a full history at once, not 0.7 s later
        for k in range(28, 40):
            self.assertEqual(drive.step({9: walk(k)}), {})
            self.assertEqual(list(drive.ready), ["4"])
        self.assertNotIn("9", drive.tracker.samples)

    def test_back_while_the_fusion_still_extrapolates_the_old_id(self):
        drive = Drive()
        self.hidden(drive, 6)
        t = T0 + drive.k * S // 10
        people = [person(4, walk(18), t - 7 * S // 10), person(9, walk(18) + [0, .5], t)]
        self.assertEqual([p.id for p in drive.memory.back(t, people, drive.tracker)], [4])
        self.assertEqual(drive.memory.names, {9: "4"})
        # The old ID is measured again: these are two people after all.
        people = [person(4, walk(19), t + S // 10), person(9, walk(19) + [0, .5], t + S // 10)]
        self.assertEqual([p.id for p in drive.memory.back(t + S // 10, people, drive.tracker)], [4, 9])

    def test_only_walking_people_are_kept(self):
        drive = Drive()
        for _ in range(10):
            drive.step({4: [2., .5]}, v=(0., 0.))
        self.assertEqual(drive.step({}, WALL), {})
        # Somebody who walked and then stopped in view is not expected to walk on.
        drive = Drive()
        for k in range(10):
            drive.step({4: walk(k)})
        drive.step({4: walk(10)}, v=(0., 0.))
        self.assertEqual(drive.step({}, WALL), {})

    def test_somebody_else_far_from_there_is_somebody_else(self):
        drive = Drive()
        self.hidden(drive, 15)
        self.assertEqual(list(drive.step({9: walk(27) + [-1.8, 0]}, (0, np.pi, 1.0))), ["4"])
        self.assertIn("9", drive.tracker.samples)

    def test_two_people_are_not_mixed_up(self):
        drive, a, b = Drive(), walk, lambda k: walk(k) + [0, 1.2]
        for k in range(12):
            drive.step({4: a(k), 5: b(k)})
        for _ in range(12):
            drive.step({}, (0, np.pi, 1.0))
        drive.step({8: b(24), 9: a(24)})
        self.assertEqual(drive.memory.names, {8: "5", 9: "4"})

    def test_no_more_people_than_the_network_and_the_grid_hold(self):
        drive = Drive()
        many = lambda k: {i: walk(k) + [0, .3 * i] for i in range(1, 13)}  # noqa: E731
        for k in range(12):
            drive.step(many(k))
        for _ in range(8):
            unseen = drive.step({40 + i: [-3, -1 - .5 * i] for i in range(5)}, (0, np.pi, 1.0))
        self.assertEqual(len(unseen), 7)
        self.assertEqual(set(unseen), {str(i) for i in range(1, 8)})  # the nearest ones

    def test_without_it_nothing_changes(self):
        """Tracker behaviour with memory off: an absence of more than 0.5 s starts a new history."""
        tracker = FusedHistories()
        for k in range(12):
            tracker.step(T0 + k * S // 10, np.zeros(2), [person(4, walk(k), T0 + k * S // 10)])
        tracker.step(T0 + 20 * S // 10, np.zeros(2), [])
        ready, warm = tracker.step(T0 + 21 * S // 10, np.zeros(2), [person(4, walk(21), T0 + 21 * S // 10)])
        self.assertEqual((ready, list(warm)), ({}, ["4"]))

    def test_paths_read_later(self):
        t = np.arange(49) * .1
        line = np.stack([t, 2 * t], 1)
        np.testing.assert_allclose(later(line, .1, 2.35), line + [2.35, 4.7], atol=1e-9)
        cov = np.arange(1, 50)[:, None, None] * np.eye(2)
        spread = later_spread(cov, 2.0)
        np.testing.assert_allclose(spread[:29], cov[20:])
        self.assertTrue((np.diff(spread[:, 0, 0]) > 0).all())
        self.assertLess(FRESH_NS, 5 * 10**8)


if __name__ == "__main__":
    unittest.main()
