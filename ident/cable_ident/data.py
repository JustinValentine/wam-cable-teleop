"""Reads the recordings, with the controller's own signals (its velocity and its acceleration filter), so that
the model that is fitted is the one that runs in the controller.

  fast excitation   t, q1-q4, tau1-tau4 at 250 Hz, the wrist held at 0
  slow sweeps       t, q, dq, tau of all joints at 500 Hz (dynamics_excitation --trajectory)"""

import numpy as np

from . import signals, slow


class Segment:
    """Part of a recording. crop is what is fitted; the rest only warms up the filters and friction elements.
    tau is the commanded torque without the wrist's gravity relative to its zero pose: what the J1-J4 model has
    to explain. axis: the one sweep it holds ('j1' .. 'm3'), or None when all joints move."""

    def __init__(self, name, T, q, dq, tau, crop, gravity, axis=None):
        self.name, self.T, self.crop, self.axis = name, T, crop, axis
        self.q, self.dq = q[:, :4], dq[:, :4]
        self.ddq = signals.controller_acceleration(self.dq, T)
        self.tau = tau[:, :4] - gravity.wrist_correction(q)
        self.tilt = gravity.tilt(q)


def read(run, arm, gravity):
    """The Segments of a run: one for the fast excitation, one per complete sweep of a slow recording."""
    d = np.loadtxt(run.path)
    if run.kind != 'slow':
        T = float(np.median(np.diff(d[:, 0])))
        q = np.hstack([d[:, 1:5], np.zeros((len(d), arm.dof - 4))])
        # left out: the arm on its way to a steady motion, and the end, where the motion dies out
        yield Segment(run.name, T, q, signals.libbarrett_velocity(q, T), d[:, 5:9],
                      slice(int(12.0 / T), len(q) - int(4.7 / T)), gravity)
        return
    if d.shape[1] != 1 + 3 * arm.dof:
        raise SystemExit('%s: %d columns, a recording of the %s has %d' % (run.name, d.shape[1], arm.name, 1 + 3 * arm.dof))
    for axis, start, duration in slow.trajectory(run.letter, run.axes)[1]:
        part = d[(d[:, 0] >= start - 1e-6) & (d[:, 0] <= start + duration + 0.5)]
        if len(part) < 2 or part[-1, 0] < start + duration - 1.0:
            print('  %s: no complete sweep %s, left out' % (run.name, axis))
            continue
        q, dq, tau = np.split(part[:, 1:], 3, axis=1)
        if not follows(q[:, :4], axis):
            print('  %s: the arm did not follow sweep %s there, left out' % (run.name, axis))
            continue
        T = float(np.median(np.diff(part[:, 0])))
        yield Segment(run.name, T, q, dq, tau, slice(int(2.0 / T), len(q) - int(1.2 / T)), gravity, axis)


def follows(q, axis):
    """Whether the arm moved along this sweep's direction and nowhere else."""
    centre, u, _ = slow.AXES[axis]
    travel = (q - centre) @ u / (u @ u)
    return np.ptp(travel) > 0.1 and np.abs(q - centre - np.outer(travel, u)).max() < 0.1
