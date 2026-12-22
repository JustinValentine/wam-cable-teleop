"""The model as linear equations: tau = G theta, with the terms the controller computes (cable_drive_model.h),
filtered like the torque."""
import numpy as np

from . import model as M, signals

NM, NJ = len(M.MOTOR_DELTAS), len(M.JOINT_DELTAS)

# The parameters, in the order of G's columns.
LABELS = (['rb%d' % c for c in M.RB_COLS] +                                    # rigid body (regressor_W.h)
          ['ms_m%d_%d' % (m, i) for m in (1, 2, 3, 4) for i in range(NM)] +    # slip forces at the motors
          ['ms_j%d_%d' % (j, i) for j in (2, 3) for i in range(NJ)] +          # slip forces on J2 and J3
          ['fv_m%d' % m for m in (1, 2, 3, 4)] +                               # viscous friction at the motors
          ['Ia_m%d' % m for m in (1, 2, 3, 4)] +                               # motor rotors
          ['off_j%d' % j for j in (1, 2, 3, 4)] +                              # constant torque per joint
          ['tilt_x', 'tilt_y'])                                                # base tilt, rad


def columns(seg, filt=signals.lowpass):
    """(G, y) of a Segment, cropped: G (n, 4, len(LABELS)), y (n, 4)."""
    q, dq, ddq = seg.q, seg.dq, seg.ddq
    n = len(q)
    spring = M.jenkins(q[:, 1:3], M.JOINT_DELTAS)
    joint = np.zeros((n, 4, 2 * NJ))
    joint[:, 1, :NJ] = spring[:, 0]
    joint[:, 2, NJ:] = spring[:, 1]
    G = np.concatenate([
        M.W_rb(q, dq, ddq),
        M.motor_to_joint(M.jenkins(q @ M.TM.T, M.MOTOR_DELTAS)),
        joint,
        M.motor_to_joint((dq @ M.TM.T)[:, :, None]),
        M.motor_to_joint((ddq @ M.TM.T)[:, :, None]),
        np.broadcast_to(np.eye(4), (n, 4, 4)),
        seg.tilt], axis=2)
    if filt is None:
        return G, seg.tau
    return filt(G.reshape(n, -1), seg.T).reshape(G.shape)[seg.crop], filt(seg.tau, seg.T)[seg.crop]
