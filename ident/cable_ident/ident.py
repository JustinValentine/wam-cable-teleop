"""The fit: one convex program for the whole model.

    minimise   ||G theta - y||^2 / N
             + sum_i lam_i ( -log det J_i + tr(J0_i^-1 J_i) )      links 1-3 stay near the CAD model
             + s sum_k (w_k - w_k+1)^2                             neighbouring slip forces are alike
    s.t.       J_i >= eps I                                        links 1-4 are physically possible
               slip forces, viscous friction, rotor inertias >= 0  the friction only takes energy out

theta = [K delta, friction, rotors, offsets, tilt]: the 22 rigid-body parameters the arm's torque depends on are
combinations K of the links' 40 standard ones delta. J_i is link i's 4x4 pseudo-inertia. See ../METHOD.md."""
import os
from collections import namedtuple

import cvxpy as cp
import numpy as np

from . import slow
from .features import LABELS, columns

HERE = os.path.dirname(os.path.abspath(__file__))
K_RB = np.load(os.path.join(HERE, 'K_rb.npy'))   # (22, 40)
DELTA_CAD = np.load(os.path.join(HERE, 'delta_cad_wam7_links1to4.npy'))  # WAM7 CAD, links 1-4
N_RB = 22
PRIOR = (1e-3, 1e-3, 1e-3, 0.0)  # lam_i. Link 4 carries the wrist, which the CAD model does not know
SMOOTH = 1e-2                    # s
EPS = 1e-5

# Equations about one joint (axis 'j1' .. 'j4') or one motor ('m2', 'm3') from one Segment, compressed: R is
# triangular and ||G theta - y|| = ||R [theta, -1]|| for every theta. n: samples; name: the recording.
Block = namedtuple('Block', 'name slow axis n R')


def blocks(seg):
    """The equations a Segment gives.
    Fast excitation: all four joints. Slow sweep of one joint: that joint only, since a joint that is held still
    carries a friction load that nothing in the recording explains. Slow sweep of one motor: the torque of that
    motor, freed of its own constant and slope along the sweep, so that it says how much friction the motor has
    and nothing about gravity."""
    G, y = columns(seg)
    if seg.axis is None or seg.axis[0] == 'j':
        for j in range(4) if seg.axis is None else [int(seg.axis[1]) - 1]:
            yield block(seg, 'j%d' % (j + 1), G[:, j], y[:, j])
        return
    centre, u, _ = slow.AXES[seg.axis]
    A = np.column_stack([np.einsum('njp,j->np', G, u), y @ u])
    travel = ((seg.q - centre) @ u / (u @ u))[seg.crop]
    free = np.linalg.qr(np.column_stack([np.ones(len(travel)), travel]))[0]
    A -= free @ (free.T @ A)
    yield block(seg, seg.axis, A[:, :-1], A[:, -1])


def block(seg, axis, G, y):
    return Block(seg.name, seg.axis is not None, axis, len(y), np.linalg.qr(np.column_stack([G, y]), mode='r'))


def rms(some, theta):
    """What theta leaves unexplained over some Blocks, N m rms."""
    return np.sqrt(sum(np.sum((b.R @ np.append(theta, -1.0)) ** 2) for b in some) / sum(b.n for b in some))


def rms_apart(some, theta, other):
    """How far the torques of two models are apart over some Blocks, N m rms."""
    return np.sqrt(sum(np.sum((b.R[:, :-1] @ (theta - other)) ** 2) for b in some) / sum(b.n for b in some))


def pseudo_inertia(d):
    """Of one link, d = [Lxx, Lxy, Lxz, Lyy, Lyz, Lzz, lx, ly, lz, m] (L about the link frame's origin, l = m c).
    numpy or cvxpy."""
    Lxx, Lxy, Lxz, Lyy, Lyz, Lzz, lx, ly, lz, m = [d[i] for i in range(10)]
    h = 0.5 * (Lxx + Lyy + Lzz)
    rows = [[h - Lxx, -Lxy, -Lxz, lx], [-Lxy, h - Lyy, -Lyz, ly], [-Lxz, -Lyz, h - Lzz, lz], [lx, ly, lz, m]]
    return np.array(rows, dtype=float) if isinstance(d, np.ndarray) else cp.bmat(rows)


def identify(some):
    """Fits the model to Blocks. Returns (theta, the four links' masses, the solver's status)."""
    R = np.linalg.qr(np.vstack([b.R for b in some]), mode='r')
    # a sample counts as four equations, one per joint, also where only one of them is used
    N = sum(b.n if not b.slow else 4 * b.n for b in some)
    names = LABELS[N_RB:]
    positive = np.array([l.startswith(('ms_', 'fv_', 'Ia_')) for l in names])
    # motor 1's rotor cannot be told from link 1's inertia: 0
    used = np.diag([0.0 if l == 'Ia_m1' else 1.0 for l in names])

    delta, rest = cp.Variable(40), cp.Variable(len(names))
    theta = cp.hstack([K_RB @ delta, used @ rest])
    cost = cp.sum_squares(R[:-1, :-1] @ theta - R[:-1, -1]) / N
    limits = [rest[k] >= 0 for k in np.flatnonzero(positive)]
    for i, lam in enumerate(PRIOR):
        J = pseudo_inertia(delta[10 * i:10 * i + 10])
        limits.append(J >> EPS * np.eye(4))
        if lam > 0:
            e, V = np.linalg.eigh(pseudo_inertia(DELTA_CAD[10 * i:10 * i + 10]))
            J0 = V @ np.diag(np.maximum(e, 1e-4)) @ V.T
            cost = cost + lam * (-cp.log_det(J) + cp.trace(np.linalg.inv(J0) @ J))
    for k in range(len(names) - 1):
        a, b = names[k], names[k + 1]
        if a.startswith('ms_') and a.rsplit('_', 1)[0] == b.rsplit('_', 1)[0]:
            cost = cost + SMOOTH * cp.square(rest[k] - rest[k + 1])

    problem = cp.Problem(cp.Minimize(cost), limits)
    try:
        problem.solve(solver='CLARABEL')
    except cp.error.SolverError:
        pass
    if problem.status not in ('optimal', 'optimal_inaccurate'):
        raise SystemExit('The fit found no solution (%s). Check the recordings with `runs`.' % problem.status)
    tail = used @ rest.value
    tail[positive] = np.maximum(tail[positive], 0.0)
    return np.concatenate([K_RB @ delta.value, tail]), delta.value[9::10], problem.status
