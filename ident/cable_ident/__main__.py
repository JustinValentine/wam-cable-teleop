"""The model of each arm's gravity, inertia and cable friction (see ident/README.md).

  runs ARM                the arm's recordings, and which ones a fit would use
  fit ARM [FILE ...]      fit the model, report how good it is, keep a record in ident/models/
  install ARM [MODEL]     write the controller's header from a record: the newest, or an older one to go back
  slow ARM                write the two slow trajectories to record
"""
import argparse
import os
import sys

from . import arms


def testvectors(arm, out):
    """The installed model's torques and the gravity model's, for comparison with the C++ versions."""
    import numpy as np
    from . import config, data, export, features, runs
    gravity = config.gravity_of(arm)
    fast = [r for r in runs.recordings(arm) if r.kind == 'fast']
    if not fast:
        raise SystemExit('No fast excitation run in %s.' % arm.recordings)
    seg = next(data.read(fast[-1], arm, gravity))
    theta = export.read_header(arm.header)
    theta[-2:] = 0.0  # the C++ model adds the tilt outside
    model = features.columns(seg, filt=None)[0] @ theta
    q = np.random.default_rng(1).uniform(-2.5, 2.5, size=(200, arm.dof))
    os.makedirs(out, exist_ok=True)
    for name, table, what in (
            ('cable_model', np.column_stack([seg.q, seg.dq, seg.ddq, model])[:3000],
             'q1-4 dq1-4 ddq1-4 model1-4 without tilt (%s, first 3000 samples of %s)' % (os.path.basename(arm.header), seg.name)),
            ('arm_gravity', np.column_stack([q, gravity.torque(q), gravity.wrist_correction(q)]),
             'q, gravity torque, wrist correction J1-J4'),
            ('arm_gravity_tilt', np.column_stack([q, gravity.tilt(q)[:, :, 0], gravity.tilt(q)[:, :, 1]]),
             'q, J1-J4 torque per rad of base tilt about x (4), about y (4)')):
        path = os.path.join(out, '%s_%s.txt' % (name, arm.name))
        np.savetxt(path, table, fmt='%.12g', header='%s: %s' % (arm.name, what))
        print('wrote', path)


def main():
    folders = argparse.ArgumentParser(add_help=False)
    folders.add_argument('arm', choices=sorted(arms.ARMS))
    folders.add_argument('--workspace', help='the folder with excitation/ and config/wam8g/ (default: the one that holds wam_ws/)')
    folders.add_argument('--package', help='the wam_teleop package (default: the folder above ident/)')
    p = argparse.ArgumentParser(prog='cable_ident', description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = p.add_subparsers(dest='command', metavar='COMMAND')
    commands.required = True
    commands.add_parser('runs', parents=[folders])
    commands.add_parser('fit', parents=[folders]).add_argument('files', nargs='*', metavar='FILE')
    commands.add_parser('install', parents=[folders]).add_argument('model', nargs='?', metavar='MODEL')
    commands.add_parser('slow', parents=[folders])
    commands.add_parser('testvectors', parents=[folders]).add_argument('out', metavar='FOLDER')
    a = p.parse_args()
    arm = arms.Arm(a.arm, a.package, a.workspace)

    if a.command == 'runs':
        from . import runs
        runs.table(arm)
    elif a.command == 'fit':
        from . import fit
        fit.main(arm, a.files)
    elif a.command == 'install':
        from . import export
        export.install(arm, a.model)
    elif a.command == 'slow':
        from . import slow
        slow.write(arm.recordings)
    else:
        testvectors(arm, a.out)


if __name__ == '__main__':
    sys.exit(main())
