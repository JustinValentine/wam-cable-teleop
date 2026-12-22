"""python -m cable_ident fit ARM: fits the model to the recordings, says how good it is, keeps a record."""
import datetime
import os

import numpy as np

from . import config, data, export, ident, model as M, runs
from .features import LABELS

# What the two arms' models leave unexplained and how much friction they have, December 2026: the verdict
# compares with these.
USUAL_REST = np.array([0.52, 0.62, 0.49, 0.35])      # N m rms on the fast excitation, the higher of the two arms
USUAL_FRICTION = np.array([1.9, 2.6, 1.8, 0.9])      # N m, sliding, J1-J4
LEVEL = 3.0                                          # degrees; more base tilt than this is not a floor


def friction(theta):
    """Sliding friction felt at each joint (N m): the slip forces of its motors and of its own elements."""
    t = dict(zip(LABELS, theta))
    total = lambda start: sum(v for l, v in t.items() if l.startswith(start))  # noqa: E731
    return np.abs(M.TM).T @ [total('ms_m%d_' % m) for m in (1, 2, 3, 4)] + [0.0, total('ms_j2_'), total('ms_j3_'), 0.0]


def tilt(theta):
    """Base tilt about x and about y, degrees."""
    return np.degrees(theta[-2:])


def choose(arm, files):
    """The runs to fit: the files given, or all that belong to the present calibration."""
    if not files:
        if len(runs.calibrated(arm.calibrations)) < 2:
            raise SystemExit('No zero and gravity calibration dates in %s, so it is not known which recordings belong '
                             'together.\nName the files to fit, all made after the last calibration: '
                             'python -m cable_ident fit %s FILE FILE ...' % (arm.calibrations, arm.name))
        chosen = runs.table(arm)
        print()
        if not any(r.kind == 'fast' for r in chosen):
            raise SystemExit('No fast excitation run since the last calibration. Record at least three, or name the files.')
        return chosen
    chosen = []
    calibration = runs.calibrated(arm.calibrations)
    for f in files:
        path = f if os.path.exists(f) else os.path.join(arm.recordings, os.path.basename(f))
        if not os.path.exists(path):
            raise SystemExit('No file %s, here or in %s.' % (f, arm.recordings))
        run = runs.read_run(path)
        reason = runs.why_not(run, calibration)
        if run.kind == 'other':
            raise SystemExit('%s: not a fast excitation, and its name does not say slow_A or slow_B.' % run.name)
        if not run.name.startswith(arm.names):
            raise SystemExit('%s is not a recording of the %s (%s).' % (run.name, arm.name, ' or '.join(arm.names)))
        print('  %s: %s%s' % (run.name, run.what, ' (%s)' % reason if reason and reason != run.what else ''))
        chosen.append(run)
    if not any(r.kind in ('fast', 'warm-up') for r in chosen):
        raise SystemExit('At least one fast excitation run is needed.')
    return chosen


def source(arm, chosen, blocks):
    """One line on what a model was made from, for the header and the arm program's start-up text."""
    used = {b.name for b in blocks}
    days = lambda rs: ' and '.join(sorted({r.when.strftime('%Y-%m-%d') for r in rs}))  # noqa: E731
    fast = [r for r in chosen if r.kind != 'slow' and r.name in used]
    slow = [r for r in chosen if r.kind == 'slow' and r.name in used]
    return '%s, excitation of %s (%d run%s), %s' % (arm.name, days(fast), len(fast), '' if len(fast) == 1 else 's',
                                                    'slow sweeps of ' + days(slow) if slow else 'no slow sweeps')


def missing(blocks):
    """What a set of recordings cannot show, as notes for the report."""
    swept = {b.axis for b in blocks if b.slow}
    if not swept:
        return ['Fast excitation only. It hardly visits the working pose and never moves slowly, so the standing load '
                'there can be off by up to 0.4 N m per joint and the friction at slow speed up to 20 % low.']
    notes = []
    joints = [j for j in ('j1', 'j2', 'j3', 'j4') if j not in swept]
    if joints:
        notes.append('No slow sweep of %s: slow friction and standing load are uncertain there.' % ' '.join(joints).upper())
    if not {'m2', 'm3'} <= swept:
        notes.append('No sweeps of motors 2 and 3 alone: when only one of them turns, the friction can be 15 % off.')
    return notes


def concerns(blocks, theta, status, older):
    """What looks wrong, each with what to do about it. older: recordings from before the calibration."""
    found = []
    if older:
        found.append('%s: older than the zero or gravity calibration. Leave out.' % ', '.join(older))
    for j in range(4):
        mine = [b for b in blocks if not b.slow and b.axis == 'j%d' % (j + 1)]
        each = [ident.rms([b], theta) for b in mine]
        worst, rest, level = int(np.argmax(each)), ident.rms(mine, theta), friction(theta)[j]
        if len(each) > 2 and each[worst] > 1.3 * np.median(each):
            found.append('J%d: %s is explained worse than the other runs (%.2f against %.2f N m). Fit again without it, '
                         'by naming the other files.' % (j + 1, mine[worst].name, each[worst], np.median(each)))
        elif rest > 1.5 * USUAL_REST[j]:
            found.append('J%d: %.2f N m not explained, usual is up to %.2f. Was something fixed to the arm, or a calibration '
                         'left out? Calibrate zero and gravity, then record again.' % (j + 1, rest, USUAL_REST[j]))
        if not 0.5 * USUAL_FRICTION[j] < level < 2.0 * USUAL_FRICTION[j]:
            found.append('J%d: friction %.2f N m, usual is about %.1f. Check the cable tension and that the joint turns '
                         'freely.' % (j + 1, level, USUAL_FRICTION[j]))
    if np.hypot(*tilt(theta)) > LEVEL:
        found.append('Base tilt %.1f degrees. Check the base with a level; if it is level, repeat the zero and gravity '
                     'calibration.' % np.hypot(*tilt(theta)))
    if status != 'optimal':
        found.append('The solver stopped early (%s). Fit again; if it stays, one of the recordings is damaged.' % status)
    return found


def report(blocks, theta, installed, found):
    line = lambda what, v: print('  %-34s' % what + ' '.join('%6.2f' % x for x in v))  # noqa: E731
    models = [('new model', theta)] + ([('installed model', installed)] if installed is not None else [])
    by_axis = lambda slow, axes, t: [ident.rms([b for b in blocks if b.slow == slow and b.axis == a], t) for a in axes]  # noqa: E731
    swept = {b.axis for b in blocks if b.slow}

    print('\n%-36s%s' % ('N m', ' '.join('%6s' % j for j in ('J1', 'J2', 'J3', 'J4'))))
    print('Torque the model does not explain (rms)')
    for name, t in models:
        line('fast excitation, ' + name, by_axis(False, ('j1', 'j2', 'j3', 'j4'), t))
    if {'j1', 'j2', 'j3', 'j4'} <= swept:
        for name, t in models:
            line('slow sweeps, ' + name, by_axis(True, ('j1', 'j2', 'j3', 'j4'), t))
    print('Friction when sliding')
    for name, t in models:
        line(name, friction(t))
    if {'m2', 'm3'} <= swept:
        print('Motor 2 alone and motor 3 alone, not explained (rms)')
        for name, t in models:
            line(name, by_axis(True, ('m2', 'm3'), t))
    print('Base tilt, degrees')
    for name, t in models:
        print('  %-34s%6.2f about x, %.2f about y' % (name, *tilt(t)))

    print()
    for note in missing(blocks):
        print('Note: ' + note)
    print('Verdict: ' + verdict(blocks, theta, installed, found))


def verdict(blocks, theta, installed, found):
    if found:
        return 'do not install this model before looking into:\n' + '\n'.join('  - ' + f for f in found)
    if not any(b.slow for b in blocks):
        return 'nothing looks wrong, but this is a first model only. Record slow A and slow B, then fit again.'
    if installed is None:
        return 'nothing looks wrong. No model is installed for this arm yet: install this one.'
    fast = lambda j, t: ident.rms([b for b in blocks if not b.slow and b.axis == 'j%d' % j], t)  # noqa: E731
    worse = ['J%d %.2f against %.2f' % (j, fast(j, installed), fast(j, theta)) for j in (1, 2, 3, 4)
             if fast(j, installed) > 1.25 * fast(j, theta)]
    if worse:
        return ('nothing looks wrong, and the installed model no longer fits the arm (not explained, N m: %s). '
                'Install the new one.' % ', '.join(worse))
    apart = ident.rms_apart(blocks, theta, installed)
    return 'nothing looks wrong. The two models differ by %.2f N m rms%s.' % (
        apart, ': too little to need installing the new one' if apart < 0.1 else '')


def main(arm, files):
    chosen = choose(arm, files)
    gravity = config.gravity_of(arm)
    blocks = []
    for run in chosen:
        print('reading %s' % run.name, flush=True)
        for seg in data.read(run, arm, gravity):
            blocks += ident.blocks(seg)
    print('fitting ...', flush=True)
    theta, masses, status = ident.identify(blocks)
    calibration = runs.calibrated(arm.calibrations)
    older = [r.name for r in chosen if calibration and r.when < max(calibration.values())]
    found = concerns(blocks, theta, status, older)
    report(blocks, theta, export.read_header(arm.header) if os.path.exists(arm.header) else None, found)

    now = datetime.datetime.now()
    path = os.path.join(arm.models, '%s_%s.json' % (arm.name, now.strftime('%Y%m%d_%H%M')))
    if os.path.exists(path):  # a second fit in the same minute
        path = path.replace('.json', now.strftime('%S.json'))
    export.write_record(path, arm=arm.name, robot=arm.robot, made=now.strftime('%Y-%m-%d %H:%M'),
                        source=source(arm, chosen, blocks),
                        calibration={k: v.strftime('%Y-%m-%d %H:%M') for k, v in calibration.items()},
                        recordings=[r.name for r in chosen], concerns=found,
                        masses=list(masses), labels=LABELS, theta=list(theta))
    print('\nRecord: %s\nThe teleop still uses the installed model.' % path)
    if not found:
        print('To install the new one: wam cal model %s  (or: python -m cable_ident install %s)' % (arm.name, arm.name))
