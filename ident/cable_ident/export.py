"""The record of a fit (ident/models/*.json) and the header the controller compiles in."""
import datetime
import glob
import hashlib
import json
import os
import re

import numpy as np

from . import model as M
from .features import LABELS


def write_record(path, **content):
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, 'w') as f:
        json.dump(content, f, indent=1)
        f.write('\n')


def find_record(arm, name=None):
    """The path of a record: the newest of the arm, or the one named (a path, or a name in ident/models)."""
    have = sorted(glob.glob(os.path.join(arm.models, arm.name + '_*.json')))
    if name is None:
        if not have:
            raise SystemExit('No model of the %s in %s: run fit first.' % (arm.name, arm.models))
        return have[-1]
    for path in (name, os.path.join(arm.models, name), os.path.join(arm.models, name + '.json')):
        if os.path.isfile(path):
            return path
    raise SystemExit('No model %s. There are:\n%s' % (name, '\n'.join('  ' + os.path.basename(p) for p in have)))


def header(record, name):
    """The C++ header of a record; name: the record's file name."""
    if record['labels'] != LABELS:
        raise SystemExit('%s: its parameters are not those of this version of the model.' % name)
    theta = np.array(record['theta'])
    t = dict(zip(LABELS, theta))
    row = lambda v: '{' + ', '.join('%.12g' % x for x in v) + '}'  # noqa: E731
    rows = lambda vs: '{' + ', '.join(row(v) for v in vs) + '}'    # noqa: E731
    beta = np.zeros(30)
    beta[M.RB_COLS] = theta[:22]
    KM, KJ = len(M.MOTOR_DELTAS), len(M.JOINT_DELTAS)
    space = 'cable_params_' + record['arm']
    source = '%s (%s)' % (record['source'], name.replace('.json', ''))
    return '\n'.join([
        '// Written by ident/ (python -m cable_ident install %s) from ident/models/%s. Do not edit.' % (record['arm'], name),
        '#pragma once', '', '#include "cable_drive_model.h"', '', 'namespace %s {' % space, '',
        'static_assert(cable_model::KM == %d && cable_model::KJ == %d, "regenerate: element counts changed");' % (KM, KJ), '',
        '// What the model was made from, for the arm program to print.',
        'inline const char* source() {', '\treturn "%s";' % source, '}', '',
        'inline cable_model::Params params() {', '\tcable_model::Params p = {',
        '\t\t%s,  // beta (regressor_W.h; friction slots 0)' % row(beta),
        '\t\t%s,  // TM' % rows(M.TM),
        '\t\t%s,  // motor slip displacements (rad)' % row(M.MOTOR_DELTAS),
        '\t\t%s,  // motor slip forces (Nm)' % rows([[t['ms_m%d_%d' % (m, i)] for i in range(KM)] for m in (1, 2, 3, 4)]),
        '\t\t%s,  // J2/J3 slip displacements (rad)' % row(M.JOINT_DELTAS),
        '\t\t%s,  // J2/J3 slip forces (Nm)' % rows([[t['ms_j%d_%d' % (j, i)] for i in range(KJ)] for j in (2, 3)]),
        '\t\t%s,  // motor viscous (Nm s/rad)' % row([t['fv_m%d' % m] for m in (1, 2, 3, 4)]),
        '\t\t%s,  // motor rotors (kg m^2)' % row([t['Ia_m%d' % m] for m in (1, 2, 3, 4)]),
        '\t\t%s,  // offsets (Nm)' % row([t['off_j%d' % j] for j in (1, 2, 3, 4)]),
        '\t\t%s,  // base tilt about x, y (rad)' % row([t['tilt_x'], t['tilt_y']]),
        '\t};', '\treturn p;', '}', '', '}  // namespace %s' % space, ''])


def read_header(path):
    """theta (in the order of LABELS) from a header."""
    with open(path) as f:
        body = re.search(r'Params p = \{(.*?)\n\t\};', f.read(), re.S).group(1)
    v = np.array([float(x) for x in re.findall(r'[-+]?\d[\d.]*(?:[eE][-+]?\d+)?', re.sub(r'//.*', '', body))])
    beta, _, _, motor, _, joint, rest = np.split(v, np.cumsum([30, M.TM.size, len(M.MOTOR_DELTAS), 4 * len(M.MOTOR_DELTAS),
                                                              len(M.JOINT_DELTAS), 2 * len(M.JOINT_DELTAS)]))
    theta = np.concatenate([beta[M.RB_COLS], motor, joint, rest])
    return np.append(theta, np.zeros(len(LABELS) - len(theta)))  # a header without a tilt: 0


def install(arm, name=None):
    path = find_record(arm, name)
    with open(path) as f:
        record = json.load(f)
    if record['arm'] != arm.name:
        raise SystemExit('%s is a model of the %s, not of the %s.' % (path, record['arm'], arm.name))
    if name is None and record.get('concerns'):
        raise SystemExit('Not installed. The newest model is %s, and its fit said:\n%s\nTo install it anyway, or an older '
                         'one, give its name.' % (os.path.basename(path), '\n'.join('  - ' + c for c in record['concerns'])))
    text = header(record, os.path.basename(path))
    with open(arm.header, 'w') as f:
        f.write(text)
    with open(arm.calibrations, 'a') as f:
        # the date of the fit, not today's: `wam cal` compares it with the zero and gravity calibrations
        f.write('%s  model    %s  %s  installed %s\n' % (record['made'], hashlib.sha1(text.encode()).hexdigest()[:8],
                                                        os.path.basename(path), datetime.date.today()))
    print('Installed: %s\n  from     %s\n  as       %s\n  noted in %s' % (record['source'], path, arm.header, arm.calibrations))
    print('To use it: wam build, then start the arm program again.')
