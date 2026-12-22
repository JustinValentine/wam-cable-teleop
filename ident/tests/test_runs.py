"""Which recordings a fit takes, and what it makes of their names. Run: python tests/test_runs.py (or pytest)."""
import datetime
import os
import sys
import tempfile

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..'))
from cable_ident import runs, slow  # noqa: E402

DAY = datetime.datetime(2026, 12, 6)
CALIBRATED = {'zero': DAY.replace(hour=16, minute=6), 'gravity': DAY.replace(hour=16, minute=25)}


def at(hour, minute=0, day=6):
    return datetime.datetime(2026, 12, day, hour, minute)


def run(name, file_time, columns=9, seconds=60.0):
    when, when_from = runs.recorded(name, file_time)
    return runs.Run(name, when, when_from, *runs.kind_of(name, columns), seconds=seconds)


def taken(*args, **kw):
    return runs.why_not(run(*args, **kw), CALIBRATED) is None


def test_date():
    copied = at(9, day=20)
    assert runs.recorded('follower_20261206_1628_2.dat', copied) == (at(16, 28), 'name')
    assert runs.recorded('slax_20261206_2.dat', at(16, 28)) == (at(16, 28), 'file')
    assert runs.recorded('slax_20261206_2.dat', copied) == (DAY, 'day')
    assert runs.recorded('slax_slow_j1_A_1207_1318.dat', copied) == (copied, 'file')


def test_kind():
    assert runs.kind_of('follower_20261206_1628_2.dat', 9) == ('fast', None, None)
    assert runs.kind_of('leader_20261206_1626_1_warmup.dat', 9)[0] == 'warm-up'
    assert runs.kind_of('leader_20261206_1700_slow_A.dat', 25) == ('slow', 'A', slow.ORDER)
    assert runs.kind_of('leader_20261206_1700_slow_standard_B.dat', 25) == ('slow', 'B', slow.ORDER)
    assert runs.kind_of('slax_slow_m2_A_1207_1355.dat', 22) == ('slow', 'A', ('m2',))
    assert runs.kind_of('wam153_battery_m_1210_0937.dat', 25) == ('slow', 'A', ('m2', 'm3'))
    assert runs.kind_of('slax_battery_1207b_1500.dat', 22) == ('slow', 'B', slow.ORDER)
    assert runs.kind_of('follower_20261206_1700_mine.dat', 22)[0] == 'other'


def test_choice():
    assert taken('follower_20261206_1628_2.dat', at(9, day=20))
    assert not taken('follower_20261206_1610_2.dat', at(9, day=20))      # after the zero, before the gravity calibration
    assert not taken('follower_20261206_1626_warmup.dat', at(16, 26))
    assert not taken('follower_20261206_1628_2.dat', at(16, 28), seconds=31.0)
    assert not taken('slax_20261112_1.dat', at(9, day=20))               # old, copied later
    assert not taken('slax_20261206_2.dat', at(9, day=20))               # that day, the hour is lost
    assert not taken('follower_20261207_1000_mine.dat', at(10), columns=22)
    assert runs.why_not(run('follower_20261207_1000_2.dat', at(10)), {}) == 'calibration date unknown'


def test_calibration_log():
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, 'calibrations.txt')
        assert runs.calibrated(path) == {}
        with open(path, 'w') as f:
            f.write('# comment\n2026-11-11 19:16  zero     163acd71  zerocal.conf\n2026-12-06 16:06  zero     163acd71  zerocal.conf\n'
                    '2026-12-06 16:25  gravity  b3e9af54  gravitycal.conf\n2026-12-07 14:25  model    --------  x.json\n')
        assert runs.calibrated(path) == CALIBRATED


def test_read_run():
    with tempfile.TemporaryDirectory() as folder:
        path = os.path.join(folder, 'leader_20261206_1628_2.dat')
        with open(path, 'w') as f:
            f.writelines('%g %s\n' % (0.004 * i, ' '.join(['0.1'] * 8)) for i in range(15000))
        r = runs.read_run(path)
        assert (r.kind, r.when) == ('fast', at(16, 28)) and abs(r.seconds - 60) < 0.1


if __name__ == '__main__':
    for name, test in sorted(globals().items()):
        if name.startswith('test_'):
            test()
            print('ok', name)
