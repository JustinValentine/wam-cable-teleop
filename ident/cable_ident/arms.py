"""The two arms: everything that differs between them, and where their files are.

  package     the wam_teleop package (default: the folder above ident/)
  workspace   the folder that holds wam_ws/, excitation/ and config/wam8g/ (default: found upward from the
              package; in a plain clone of the repository, its folder workspace/)
Set others with --package and --workspace, or WAM_TELEOP_PACKAGE and WAM_WORKSPACE."""
import os

ARMS = {
    # config: libbarrett's configuration of the arm; group: the arm's name inside it
    # names: what the arm's recordings start with (the second is the older name)
    'follower': dict(robot='slax', config='config/follower-slax-skid-ft/wam7w.conf', group='wam7w', dof=7,
                     names=('follower_', 'slax_')),
    'leader': dict(robot='WAM 153', config='config/wam8g/wam8g.conf', group='wam8g', dof=8,
                   names=('leader_', 'wam153_')),
}


class Arm:
    def __init__(self, name, package=None, workspace=None):
        self.name = name
        self.__dict__.update(ARMS[name])
        self.package = os.path.abspath(package or os.environ.get('WAM_TELEOP_PACKAGE') or
                                       os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..'))
        self.workspace = os.path.abspath(workspace or os.environ.get('WAM_WORKSPACE') or default_workspace(self.package))
        # the leader's configuration is in the workspace, the follower's in the package
        roots = [self.workspace, os.path.join(self.package, 'workspace'), self.package]
        found = [r for r in roots if os.path.exists(os.path.join(r, self.config))]
        if not found:
            raise SystemExit('No %s in %s. Give the folder with excitation/ and config/ as --workspace.' % (
                self.config, ' or '.join(roots)))
        self.config = os.path.join(found[0], self.config)
        self.calibrations = os.path.join(os.path.dirname(self.config), 'calibrations.txt')  # the log of its calibrations
        self.recordings = os.path.join(self.workspace, 'excitation')
        self.models = os.path.join(self.package, 'ident', 'models')
        self.header = os.path.join(self.package, 'src', 'lib', 'cable_params_%s.h' % name)


def default_workspace(package):
    folder = package
    while os.path.dirname(folder) != folder:
        folder = os.path.dirname(folder)
        if os.path.isdir(os.path.join(folder, 'wam_ws')):
            return folder
    return os.path.join(package, 'workspace')
