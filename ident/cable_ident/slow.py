"""The slow trajectories (python -m cable_ident slow ARM): what the fast excitation cannot show, the friction
at teleop speeds and after a turn, and the standing load at the teleop's working pose.

One recording plays six sweeps about that pose, one after the other: J1, J3, J4, J2 alone, then motor 2 alone
and motor 3 alone (J2 and J3 move together so that only one motor of their differential turns).
  A  speed ladder: steady passes both ways at 3 to 200 mrad/s
  B  starts after stops of 0.5 to 20 s, then turns without a stop, in loops of 1024 down to 64 motor counts
File format (dynamics_excitation --trajectory): t, q1-q4, dq1-dq4 at 100 Hz."""
import os

import numpy as np

from .model import TM

DT = 0.01
LOWER = np.array([-2.4, -1.8, -2.5, -0.8])  # J1-J4 bounds of dynamics_excitation
UPPER = np.array([2.4, 1.8, 2.5, 3.0])
WORK = np.array([1.568, -1.572, -1.568, 1.575])  # the working pose
WORK_J2 = np.array([1.568, -1.45, -1.568, 1.575])  # the same with J2 off its bound, for the sweeps that move J2
K = 28.25 / 16.8155

ORDER = ('j1', 'j3', 'j4', 'j2', 'm2', 'm3')
# per sweep: centre, joint motion per unit of travel, travel (rad) that a full turn takes up
AXES = {
    'j1': (WORK, np.array([1.0, 0, 0, 0]), 0.52 / 42.0 + 2 * 1.6 / 750),
    'j2': (WORK_J2, np.array([0, 1.0, 0, 0]), 0.52 / 28.25 + 2 * 2.1 / 1000),
    'j3': (WORK, np.array([0, 0, 1.0, 0]), 0.52 / 16.8155 + 2 * 1.7 / 400),
    'j4': (WORK, np.array([0, 0, 0, 1.0]), 0.52 / 18.0 + 2 * 0.7 / 200),
    'm2': (WORK_J2, np.array([0, 0.5, -0.5 * K, 0]), 0.52 / 28.25 + 2 * 1.2 / 400),
    'm3': (WORK_J2, np.array([0, 0.5, 0.5 * K, 0]), 0.52 / 28.25 + 2 * 1.2 / 400),
}
REACH = 0.25  # largest travel either side of the centre in A


class Travel:
    """Travel along one axis: a speed command built piece by piece, smoothed and integrated."""

    def __init__(self):
        self.speed, self.blend = [], []

    def hold(self, seconds, blend=0.5):
        n = int(round(seconds / DT))
        self.speed += [0.0] * n
        self.blend += [blend] * n

    def move(self, distance, speed, blend=0.5):
        n = max(int(round(abs(distance) / speed / DT)), 1)
        self.speed += [distance / (n * DT)] * n
        self.blend += [blend] * n

    def path(self):
        speed, blend = np.array(self.speed), np.array(self.blend)
        out = np.zeros_like(speed)
        for b in sorted(set(self.blend)):  # each piece smoothed over its own blend time
            window = np.hanning((int(round(b / DT)) | 1) + 2)[1:-1]
            out += np.convolve(np.where(blend == b, speed, 0.0), window / window.sum(), 'same')
        return np.concatenate([[0.0], np.cumsum(out) * DT])


def speed_ladder(turn, count):
    s = Travel()
    s.hold(2.0)
    s.move(-REACH, 0.05)
    s.hold(1.0)
    for v in (0.05, 0.003, 0.006, 0.012, 0.025, 0.1, 0.2):
        stroke = 2 * REACH if v == 0.05 else min(2 * REACH, turn + max(0.04, 2.5 * v))
        for direction in (1, -1, 1, -1):
            s.move(direction * stroke, v)
            s.hold(1.5)
    s.move(REACH, 0.05)
    s.hold(2.0)
    return s


def starts_and_turns(turn, count):
    step = turn + 0.025
    reach = max(step, 1024 * count) + 0.03
    s = Travel()
    s.hold(2.0)
    for d in (reach, -2 * reach, 2 * reach, -2 * reach, reach - step):
        s.move(d, 0.05)
        s.hold(1.0)
    s.move(0.02, 0.02)  # so that the first start below is a turn back
    s.hold(1.0)
    s.move(-0.02, 0.02)
    for stop in (0.5, 2.0, 6.0, 20.0):
        for d in (step, step, -step, -step):
            s.hold(stop + 0.3, 0.3)
            s.move(d, 300 * count, 0.3)
    s.hold(1.0, 0.3)
    s.move(step, 0.05)
    s.hold(1.0)

    def loops(counts, cycles, rate):
        a, v = counts * count, min(rate, 4 * counts) * count
        s.move(a, v, 0.2)
        for _ in range(cycles):
            s.move(-2 * a, v, 0.2)
            s.move(2 * a, v, 0.2)
        s.move(-a, v, 0.2)

    for counts, cycles in ((1024, 2), (512, 2), (256, 3), (128, 3), (64, 4), (128, 2), (256, 2), (512, 1), (1024, 1)):
        loops(counts, cycles, 400)
    s.hold(1.0, 0.2)
    loops(512, 2, 100)
    s.hold(2.0, 0.2)
    return s


def sweep(axis, letter):
    """One sweep: (n, 8) q1-q4, dq1-dq4 at 100 Hz, from rest to rest at its centre."""
    centre, direction, turn = AXES[axis]
    count = 2 * np.pi / 4096 / np.abs(TM @ direction).max()  # one motor count, as travel
    travel = {'A': speed_ladder, 'B': starts_and_turns}[letter](turn, count).path()
    q = centre + np.outer(travel, direction)
    assert abs(travel[-1]) < 2e-3 and (q > LOWER + 0.05).all() and (q < UPPER - 0.05).all()
    return np.round(np.hstack([q, np.gradient(q, DT, axis=0)]), 6)


def trajectory(letter, axes=ORDER):
    """The sweeps one after the other, a smooth 6 s move and a 2 s pause where the centre changes.
    Returns the (n, 9) table t, q1-q4, dq1-dq4 and where each sweep is: [(axis, start, duration)]."""
    rows, parts = [], []
    for axis in axes:
        part = sweep(axis, letter)
        if rows and not np.allclose(rows[-1][-1, :4], part[0, :4]):
            a, b = rows[-1][-1, :4], part[0, :4]
            s = np.arange(1, int(6.0 / DT) + 1)[:, None] / int(6.0 / DT)
            rows.append(np.hstack([a + (10 * s**3 - 15 * s**4 + 6 * s**5) * (b - a),
                                   (30 * s**2 - 60 * s**3 + 30 * s**4) / 6.0 * (b - a)]))
            rows.append(np.tile(np.hstack([b, np.zeros(4)]), (int(2.0 / DT), 1)))
        parts.append((axis, sum(len(r) for r in rows) * DT, (len(part) - 1) * DT))
        rows.append(part)
    table = np.vstack(rows)
    assert np.abs(np.diff(table[:, :4], axis=0)).max() / DT < 0.95, 'the program refuses 1 rad/s'
    return np.column_stack([np.arange(len(table)) * DT, table]), parts


def write(folder):
    os.makedirs(folder, exist_ok=True)
    for letter, what in (('A', 'speed ladders, 3-200 mrad/s'), ('B', 'starts after stops, and turns')):
        table, parts = trajectory(letter)
        path = os.path.join(folder, 'slow_standard_%s.txt' % letter)
        np.savetxt(path, table, fmt=['%.2f'] + ['%.6f'] * 8,
                   header='slow sweeps %s: %s (%s); t q1-q4 dq1-dq4' % (letter, ' '.join(ORDER), what))
        print('wrote %s  (%.1f minutes)' % (path, table[-1, 0] / 60))
