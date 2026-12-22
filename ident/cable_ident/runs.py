"""The recordings of an arm: what each one is, when it was made, and which of them belong together."""
import datetime
import os
import re

from . import slow

FULL_LENGTH = 58.0  # s; a fast excitation run that lasts less was stopped early


class Run:
    """One recording. kind: 'fast', 'warm-up', 'slow' or 'other'. A slow one also has its letter (A or B)
    and its sweeps."""

    def __init__(self, path, when, when_from, kind, letter=None, axes=None, seconds=None):
        self.path, self.name = path, os.path.basename(path)
        self.when, self.when_from = when, when_from
        self.kind, self.letter, self.axes, self.seconds = kind, letter, axes, seconds

    @property
    def what(self):
        if self.kind == 'slow':
            return 'slow %s%s' % (self.letter, '' if self.axes == slow.ORDER else ' (%s)' % ' '.join(self.axes))
        return {'fast': 'fast excitation'}.get(self.kind, self.kind)


def recorded(name, file_time):
    """When a recording was made, and how we know that:
      'name'  the date and time in its name
      'file'  the file's own time, when the name has no time
      'day'   the day in its name, when the file's time is of another day (a copy)"""
    m = re.search(r'_(20\d{6})(?:_(\d{4}))?(?!\d)', name)
    if not m:
        return file_time, 'file'
    if m.group(2):
        return datetime.datetime.strptime(m.group(1) + m.group(2), '%Y%m%d%H%M'), 'name'
    day = datetime.datetime.strptime(m.group(1), '%Y%m%d')
    # up to noon of the next day: a run in the evening, seen from a computer whose clock is on UTC
    if day <= file_time < day + datetime.timedelta(hours=36):
        return file_time, 'file'
    return day, 'day'


def kind_of(name, columns):
    """(kind, letter, sweeps) from the name and the number of columns: 9 for the fast excitation (t, four
    angles, four torques), more for a recording of all joints."""
    if columns != 9:
        m = re.search(r'slow_([jm]\d)_([AB])(?![A-Za-z0-9])', name)  # one sweep alone
        if m and m.group(1) in slow.ORDER:
            return 'slow', m.group(2), (m.group(1),)
        m = re.search(r'slow_(?:standard_)?([AB])(?![A-Za-z0-9])', name)
        if m:
            return 'slow', m.group(1), slow.ORDER
        # names used in December 2026: these begin like the standard ones, and "m" is m2 and m3 of A
        m = re.search(r'battery_(A|B|1207b|m)(?![A-Za-z0-9])', name)
        if m:
            return 'slow', {'A': 'A', 'm': 'A'}.get(m.group(1), 'B'), ('m2', 'm3') if m.group(1) == 'm' else slow.ORDER
        return 'other', None, None
    return ('warm-up' if 'warm' in name.lower() else 'fast'), None, None


def read_run(path):
    """A Run from its file: only the first and the last line are read."""
    with open(path, 'rb') as f:
        first = f.readline().split()
        f.seek(max(0, os.path.getsize(path) - 4000))
        last = f.read().split(b'\n')
    try:
        seconds = float(last[-1 if last[-1].strip() else -2].split()[0]) - float(first[0])
    except (IndexError, ValueError):
        seconds = 0.0
    name = os.path.basename(path)
    when, when_from = recorded(name, datetime.datetime.fromtimestamp(os.path.getmtime(path)))
    return Run(path, when, when_from, *kind_of(name, len(first)), seconds=seconds)


def recordings(arm):
    """All of an arm's recordings, oldest first."""
    if not os.path.isdir(arm.recordings):
        raise SystemExit('No folder %s. Give the folder that holds excitation/ as --workspace.' % arm.recordings)
    found = [read_run(os.path.join(arm.recordings, n)) for n in sorted(os.listdir(arm.recordings))
             if n.startswith(arm.names) and n.endswith('.dat')]
    return sorted(found, key=lambda r: r.when)


def calibrated(path):
    """{'zero': time, 'gravity': time} from an arm's calibrations.txt: the last line of each kind."""
    last = {}
    if os.path.exists(path):
        with open(path) as f:
            for line in f:
                word = line.split('#')[0].split()
                if len(word) >= 3 and word[2] in ('zero', 'gravity'):
                    last[word[2]] = datetime.datetime.strptime(word[0] + ' ' + word[1], '%Y-%m-%d %H:%M')
    return last


def why_not(run, calibration):
    """Why `fit` leaves a recording out, or None. calibration: what calibrated() returns."""
    if run.kind == 'other':
        return 'not a known recording'
    if len(calibration) < 2:
        return 'calibration date unknown'
    last = max(calibration.values())
    if run.when_from == 'day' and run.when.date() == last.date():
        return 'made on the day of the calibration, before or after it is not known'
    if run.when < last:
        return 'older than the calibration'
    if run.kind == 'warm-up':
        return 'warm-up'
    if run.kind == 'fast' and run.seconds < FULL_LENGTH:
        return 'stopped early'
    return None


def table(arm):
    """Prints the arm's recordings; returns those `fit` takes."""
    calibration, found = calibrated(arm.calibrations), recordings(arm)
    print('%s (%s)' % (arm.name, arm.robot))
    for kind in ('zero', 'gravity'):
        print('  %-7s calibration  %s' % (kind, calibration[kind].strftime('%Y-%m-%d %H:%M') if kind in calibration
                                          else 'date unknown: no line in ' + arm.calibrations))
    if len(calibration) == 2 and calibration['gravity'] < calibration['zero']:
        print('  The gravity calibration is older than the zero calibration: do it again before recording.')
    print('  recordings in %s\n' % arm.recordings)
    if not found:
        print('No recordings (files %s).' % ' or '.join(n + '*.dat' for n in arm.names))
        return []
    width = max(len(r.name) for r in found)
    print('%-*s  %-17s  %-24s  %8s  %s' % (width, 'recording', 'made', 'kind', 'length', 'used by fit'))
    for r in found:
        reason = why_not(r, calibration)
        length = '%.0f s' % r.seconds if r.seconds < 100 else '%.1f min' % (r.seconds / 60)
        made = r.when.strftime({'name': '%Y-%m-%d %H:%M', 'file': '%Y-%m-%d %H:%M*', 'day': '%Y-%m-%d'}[r.when_from])
        print('%-*s  %-17s  %-24s  %8s  %s' % (width, r.name, made, r.what, length, 'no: ' + reason if reason else 'yes'))
    if any(r.when_from == 'file' for r in found):
        print("\n* the file's own time: its name has none")
    return [r for r in found if why_not(r, calibration) is None]
