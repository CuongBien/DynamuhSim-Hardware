"""People out of sight for a moment. The robot goes on expecting them where their last forecast says.

Without this a person is gone 0.5 s after the last measurement (MAX_GAP_NS), although the forecast reaches 4.8 s, and the
planner drives as if the way were free. Only the forecast is kept: it was made from real measurements, it slows down, turns
and gets less certain as the network said. Nothing is measured, so the networks never see it as history.

Only people who were walking are kept. Somebody who stood still is an obstacle the LiDAR and the costmap go on seeing, and
waiting for them blocked the robot in front of two people talking each time it turned its camera away.

Somebody is forgotten when the LiDAR looks through the place where they should be, when they are back, or after keep_ns.
"""

from dataclasses import dataclass, replace

import numpy as np
from stgcnn_core import MAX_TRACKS
from tracking import assign

FRESH_NS = 150_000_000  # a forecast is worth keeping while it ends at a measurement not older than this
VIEW_NS = 500_000_000  # an older scan says nothing about now
LEG, BEYOND, SIGHT = 0.15, 0.35, 5.0  # m: half width looked at, how far behind the place a ray must end, and the range
EMPTY = 2  # times in a row that the place has to be empty
BACK, BACK_MOST = 0.4, 1.2  # m: somebody new this near to where a lost person should be, plus two deviations, is that person
STEP, SCENARIO_STEP = 0.1, 0.4  # s between the samples of a message


def later(points, step, seconds):
    """The same samples of a path (..., T, 2) counted from seconds later. Behind its end it goes straight on."""
    points = np.asarray(points, float)
    last = points.shape[-2] - 1
    at = np.arange(last + 1) + seconds / step
    i = np.minimum(at.astype(int), last - 1)
    w = np.minimum(at, last) - i
    tail = round(0.8 / step)
    speed = (points[..., -1:, :] - points[..., -1 - tail:-tail, :]) / tail
    return (points[..., i, :] * (1 - w)[:, None] + points[..., i + 1, :] * w[:, None]
            + speed * np.maximum(at - last, 0)[:, None])


def later_spread(cov, seconds):
    """Like later() for the covariances (T, 2, 2) every 100 ms. Behind the end the deviation grows with the time."""
    cov = np.asarray(cov, float)
    last = len(cov) - 1
    at = np.arange(last + 1) + seconds / STEP
    i = np.minimum(at.astype(int), last - 1)
    w = (np.minimum(at, last) - i)[:, None, None]
    return (cov[i] * (1 - w) + cov[i + 1] * w) * np.maximum(at / last, 1)[:, None, None] ** 2


@dataclass
class Kept:
    stamp: int
    mean: np.ndarray
    cov: np.ndarray
    scenarios: np.ndarray | None
    samples: tuple  # measurements of this person, for when they are back
    empty: int = 0

    def at(self, t):
        seconds = (t - self.stamp) * 1e-9
        return Kept(self.stamp, later(self.mean, STEP, seconds), later_spread(self.cov, seconds),
                    None if self.scenarios is None else later(self.scenarios, SCENARIO_STEP, seconds), self.samples)


class Memory:
    def __init__(self, keep_ns):
        self.keep_ns = keep_ns
        self.people, self.names = {}, {}  # ID -> Kept, and new ID of the fusion -> ID that person had before
        self.view = None

    def scan(self, ns, origin, bearings, ranges):
        """Where the LiDAR looked: directions in odom and how far each ray went, inf where nothing came back."""
        self.view = ns, np.asarray(origin, float), np.asarray(bearings, float), np.asarray(ranges, float)

    def looks_empty(self, t, places):
        """For each place whether rays went through it and ended well behind it."""
        places = np.asarray(places, float).reshape(-1, 2)
        if self.view is None or not 0 <= t - self.view[0] <= VIEW_NS:
            return np.zeros(len(places), bool)
        _, origin, bearings, ranges = self.view
        to = places - origin
        d = np.hypot(*to.T)
        off = np.abs((bearings - np.arctan2(to[:, 1], to[:, 0])[:, None] + np.pi) % (2 * np.pi) - np.pi)
        rays = off <= np.arctan2(LEG, np.maximum(d, 0.1))[:, None]
        through = (rays & (ranges > (d + BEYOND)[:, None])).sum(1)
        return (d <= SIGHT) & (rays.sum(1) > 0) & (through >= 0.8 * rays.sum(1))

    def back(self, t, people, tracker):
        """Give people of the fusion who come back their old ID and history. people: FusedPerson of this message."""
        measured = {p.id: p.measured is not None and t - p.measured <= FRESH_NS for p in people}
        self.names = {new: old for new, old in self.names.items() if new in measured and not measured.get(int(old))}
        here = {self.names.get(k, str(k)) for k, now in measured.items() if now}
        lost = {k: kept.at(t) for k, kept in self.people.items() if k not in here and t - kept.stamp <= self.keep_ns}
        new = [p for p in people if measured[p.id] and p.id not in self.names and str(p.id) not in self.people
               and str(p.id) not in tracker.known]
        if new and lost:
            old = list(lost)
            gate = np.array([self.gate(lost[k]) for k in old])
            for i, j in assign(np.array([lost[k].mean[0] for k in old]), np.array([p.xy for p in new]), gate[:, None]):
                self.names[new[j].id] = old[i]
        out, renamed = [], set(self.names.values())
        for p in people:
            key = self.names.get(p.id, str(p.id))
            if p.id not in self.names and key in renamed:
                continue  # what the fusion still extrapolates of somebody who is back under another ID
            if measured[p.id] and key in self.people and key not in tracker.known:
                tracker.restore(key, self.people[key].samples)
            out.append(p if key == str(p.id) else replace(p, id=int(key)))
        return out

    def learn(self, t, messages, tracker):
        """Keep the forecasts of walking people that end at a measurement."""
        for m in messages:
            key = str(m.id)
            if m.standing:
                self.people.pop(key, None)
                continue
            if len(m.mean_x) and t - (samples := tracker.seen(key))[-1][0] <= FRESH_NS:
                cov = np.array([[m.cov_xx, m.cov_xy], [m.cov_xy, m.cov_yy]]).transpose(2, 0, 1)
                scenarios = np.stack([m.scenario_x, m.scenario_y], -1).reshape(-1, 13, 2) if len(m.scenario_x) else None
                self.people[key] = Kept(t, np.stack([m.mean_x, m.mean_y], 1), cov, scenarios, tuple(samples))

    @staticmethod
    def gate(now):
        return min(BACK + 2 * np.sqrt(np.linalg.eigvalsh(now.cov[0])[-1]), BACK_MOST)

    def missing(self, t, center, present, tracker):
        """ID -> Kept from now on, of people who should still be there, nearest first. present: ID -> xy of those with a forecast."""
        found = {}
        for key, kept in list(self.people.items()):
            if t - kept.stamp > self.keep_ns:
                del self.people[key]
            elif key not in present:
                now = kept.at(t)
                places = now.mean[:1] if now.scenarios is None else now.scenarios[:, 0]
                kept.empty = kept.empty + 1 if self.looks_empty(t, places).mean() > 0.5 else 0
                # Somebody who appeared here since then is most likely the same person under another ID, and two people
                # do not stand in one place.
                again = any(np.linalg.norm(xy - now.mean[0]) <= (self.gate(now) if tracker.seen(k)[0][0] > kept.stamp else BACK)
                            for k, xy in present.items())
                if kept.empty >= EMPTY or again:
                    del self.people[key]
                else:
                    found[key] = now
        nearest = sorted(found, key=lambda k: np.linalg.norm(found[k].mean[0] - center))
        return {key: found[key] for key in nearest[:max(MAX_TRACKS - len(present), 0)]}
