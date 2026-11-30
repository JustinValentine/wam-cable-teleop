#!/usr/bin/env python3
"""The accelerometer in the follower's force/torque sensor: what one recording says about it.

  ft_accel_check.py FOLLOWER.tlog [--tool ft_tool.conf] [--now-scale s] [--free A,B]

The recording is a follower's, made with the accelerometer read (follower --ft-accel, or 'a' in
its pane; lib/ft_barrett.h). The teleop does not use the accelerometer; this script says whether
it could, in five parts:

  1  did it answer every cycle, and did reading it cost the force/torque readings or the loop
     anything (compared with the part of the same recording made with it off, if there is one);
  2  what it reads: size at rest, resolution, how often its value is renewed, noise;
  3  its axes, scale and offset, fitted on the still moments of the recording (it reads gravity
     there; the wrist has to have been still in several orientations);
  4  in free motion, how much of the sensor's force and torque is the gripper's own inertia as
     the accelerometer sees it: the mass that fits, and what is left;
  5  the same as the joint torques sent to the leader: as measured, as --ft-inertia makes them
     now (through two low-passes), and with the accelerometer; and how late each one is at a
     contact.

What to do in the recording: link, then about a minute in free air with slow and brisk moves and
wrist turns, a few two-second pauses with the gripper pointing different ways, then a dozen taps
and presses on something firm.

The gripper (--tool, default: the --ft-tool of the recording's command line, looked for in this
repository) gives the mass and centre of mass. Only numpy is needed.
"""
import argparse
import os
import sys

import numpy as np

try:
    from scipy.signal import lfilter
except ImportError:  # numpy alone: the same filter, slower
    lfilter = None

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import teleop_log  # noqa: E402

T = 0.002
G = 9.81
PI = np.pi
# The follower's DH rows as libbarrett reads them (alpha/pi, a, d, theta offset/pi); the last
# frame is the tool plate. Checked below against what the program itself recorded.
DH = np.array([[-0.5, 0, 0, 0], [0.5, 0, 0, 0], [-0.5, 0.045, 0.55, 0], [0.5, -0.045, 0, 0],
               [-0.5, 0, 0.3, 0], [0.5, 0, 0, 0], [0, 0, 0.0609, 0]])
HP_OMEGA, LP_OMEGA = 25.0, 50.0  # rad/s: the loop's acceleration chain (follower.cpp)


def onepole(x, g, start=None):
    """y += g (x - y) along axis 0, from y = x[0] (or `start`)."""
    x = np.asarray(x, float)
    first = x[0] if start is None else np.zeros_like(x[0]) + start
    if lfilter is not None:
        return lfilter([g], [1.0, g - 1.0], x, axis=0, zi=((1.0 - g) * first)[None])[0]
    y = np.empty_like(x)
    acc = np.array(first, float)
    for i in range(len(x)):
        acc = acc + g * (x[i] - acc)
        y[i] = acc
    return y


def lowpass(x, hz):
    return onepole(x, 1.0 - np.exp(-2.0 * PI * hz * T))


def highpass(x, hz):
    return x - lowpass(x, hz)


def rms(x, axis=0):
    return np.sqrt(np.mean(np.square(x), axis=axis))


def dilate(mask, n):
    """True within n samples of a True."""
    if n <= 0 or not mask.any():
        return mask.copy()
    c = np.convolve(mask.astype(float), np.ones(2 * n + 1), 'same')
    return c > 0.5


def runs(mask):
    """(start, end) of each run of True, end exclusive."""
    d = np.diff(np.concatenate([[0], mask.astype(int), [0]]))
    return list(zip(np.flatnonzero(d == 1), np.flatnonzero(d == -1)))


def fk(q, tool=None):
    """z axes (n, 7, 3) and origins (n, 7, 3) of the joints, the tool frame's rotation (n, 3, 3)
    and the position of its origin, or of the point `tool` given in it."""
    n = len(q)
    Tm = np.broadcast_to(np.eye(4), (n, 4, 4)).copy()
    zs, origins = [], []
    for i in range(7):
        al, a, d, off = DH[i]
        zs.append(Tm[:, :3, 2].copy())
        origins.append(Tm[:, :3, 3].copy())
        th = q[:, i] + off * PI
        ct, st, ca, sa = np.cos(th), np.sin(th), np.cos(al * PI), np.sin(al * PI)
        A = np.zeros((n, 4, 4))
        A[:, 0, 0], A[:, 0, 1], A[:, 0, 2], A[:, 0, 3] = ct, -st * ca, st * sa, a * ct
        A[:, 1, 0], A[:, 1, 1], A[:, 1, 2], A[:, 1, 3] = st, ct * ca, -ct * sa, a * st
        A[:, 2, 1], A[:, 2, 2], A[:, 2, 3], A[:, 3, 3] = sa, ca, d, 1.0
        Tm = Tm @ A
    R, p = Tm[:, :3, :3], Tm[:, :3, 3]
    if tool is not None:
        p = p + np.einsum('nij,j->ni', R, np.asarray(tool, float))
    return np.stack(zs, 1), np.stack(origins, 1), R, p


def jacobians(q, tool=None):
    """Linear and angular Jacobians (n, 3, 7), world axes, and the tool frame's rotation."""
    z, o, R, p = fk(q, tool)
    return np.transpose(np.cross(z, p[:, None, :] - o), (0, 2, 1)), np.transpose(z, (0, 2, 1)), R


def read_tool(path):
    """mass, centre of mass from the tool frame's origin, the sensor's axes (lib/ft_core.h, Tool)."""
    v = {}
    with open(path) as f:
        for line in f:
            line = line.split('#')[0]
            if '=' in line:
                k, _, x = line.partition('=')
                v[k.strip()] = float(x)
    rot = np.array([[v.get('rot_%s%s' % (a, b), 1.0 if a == b else 0.0) for b in 'xyz'] for a in 'xyz'])
    com = np.array([v.get('com_' + a, 0.0) + v.get('origin_' + a, 0.0) for a in 'xyz'])
    return v['mass'], com, rot


def find_tool(note, given):
    if given:
        return given
    words = note.split()
    if '--ft-tool' in words:
        p = words[words.index('--ft-tool') + 1]
        if os.path.exists(p):
            return p
        tail = p.split('wam_teleop/', 1)[-1]
        here = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), tail)
        if os.path.exists(here):
            return here
    return None


def option(note, name, default):
    words = note.split()
    try:
        return float(words[words.index(name) + 1])
    except (ValueError, IndexError):
        return default


def similarity(x, y, w):
    """k, R, c with y ~ k R x + c (weights w); R a rotation or, if that fits better, a mirror
    image of one (then `mirrored`). Umeyama's closed form."""
    w = w / w.sum()
    mx, my = w @ x, w @ y
    X, Y = x - mx, y - my
    S = (Y * w[:, None]).T @ X
    U, D, Vt = np.linalg.svd(S)
    R = U @ Vt
    k = D.sum() / (w @ (X * X).sum(1))
    c = my - k * R @ mx
    return k, R, c, np.linalg.det(R) < 0


def angle_between(Ra, Rb):
    return np.degrees(np.arccos(np.clip((np.trace(Ra.T @ Rb) - 1.0) / 2.0, -1.0, 1.0)))


def part1(log, on):
    print('1  Reading it')
    new = log['ft_acc_new'] > 0
    gaps = [b - a for a, b in runs(on & ~new)]
    print('   an accelerometer reading in %.2f %% of the %d cycles it was asked for (%.0f s); longest gap %d cycles'
          % (100.0 * new[on].mean(), on.sum(), on.sum() * T, max(gaps) if gaps else 0))
    ft = log['ft_new'] > 0
    rows = [('with it', on)]
    if (~on).sum() > 2500:
        rows.append(('without', ~on))
    for name, m in rows:
        dt, poll = log['dt'][m], log['ft_poll'][m]
        print('   %s: force/torque reading in %.2f %% of cycles; sensor read %.0f us median, %.0f us 99 %%, %.0f us max; '
              'cycle %.4f ms 99 %%, %.4f ms max' % (name, 100.0 * ft[m].mean(), 1e6 * np.nanmedian(poll),
                                                   1e6 * np.nanpercentile(poll, 99), 1e6 * np.nanmax(poll),
                                                   1e3 * np.percentile(dt, 99), 1e3 * dt.max()))
    if len(rows) == 1:
        print('   (no stretch without it in this recording to compare with: start with it off and press a, or compare '
              'with an earlier session)')
    return new[on].mean(), ft[on].mean()


def part2(log, on, still):
    print('2  What it reads')
    new = log['ft_acc_new'] > 0
    a = log['ft_acc'][new]
    steps = []
    for k in range(3):
        u = np.unique(a[:, k])
        steps.append(np.diff(u).min() if len(u) > 1 else np.nan)
    changed = (np.diff(a, axis=0) != 0).any(1)
    print('   %d readings; size median %.3f (9.81 if it is in m/s^2 and mostly at rest); smallest step %s (1/1024 = %.5f)'
          % (len(a), np.median(np.linalg.norm(a, axis=1)), np.round(steps, 5), 1.0 / 1024))
    print('   a reading differs from the one before in %.1f %% of cycles (well under 100: it renews its value slower '
          'than the loop asks)' % (100.0 * changed.mean()))
    noise = []
    for s, e in runs(still & on):
        seg = log['ft_acc'][s:e]
        if len(seg) >= 100:
            noise.append((seg - lowpass(seg, 2.0))[50:].std(0))
    if noise:
        print('   noise while still, rms per axis: %s m/s^2 (%d pauses)' % (np.round(np.median(noise, axis=0), 4), len(noise)))


def part3(log, on, still, rot_tool):
    """The accelerometer's axes: at rest, k R (reading - b) = -g x (gravity's direction in the
    tool frame), the specific force. Returns (k, R, b) or None."""
    print('3  Its axes (still moments: every joint under 0.03 rad/s for 0.3 s and more)')
    xs, ys, ws = [], [], []
    for s, e in runs(still & on):
        if e - s >= 150:
            xs.append(log['ft_acc'][s + 25:e - 25].mean(0))
            ys.append(-G * log['ft_g'][s + 25:e - 25].mean(0))
            ws.append(e - s - 50)
    if len(xs) < 4:
        print('   only %d still moments: not enough to fit its axes. Pause a few times with the gripper pointing '
              'different ways.' % len(xs))
        return None
    x, y, w = np.array(xs), np.array(ys), np.array(ws, float)
    spread = np.linalg.svd((y - (w / w.sum()) @ y) / G * np.sqrt(w / w.sum())[:, None], compute_uv=False)
    k, R, c, mirrored = similarity(x, y, w)
    res = y - (k * x @ R.T + c)
    b = -np.linalg.solve(k * R, c)
    print('   %d still moments, %.0f s; gravity seen from them spreads %s (three well above 0.05 are needed)'
          % (len(x), w.sum() * T, np.round(spread, 2)))
    print('   scale %.4f (1: m/s^2 as the library says%s); offset %s m/s^2; left unexplained %.3f m/s^2 rms (%.2f degrees)'
          % (k, '; 9.81 would be g' if abs(k - 1) > 0.2 else '', np.round(b, 3), np.sqrt((w @ (res ** 2).sum(1)) / w.sum()),
             np.degrees(np.sqrt((w @ (res ** 2).sum(1)) / w.sum()) / G)))
    if mirrored:
        print('   its axes are a mirror image of a right-handed set (or it reports gravity, not the specific force): '
              'kept as fitted.')
    print('   its axes in the tool frame (v_tool = R v_accelerometer):')
    for r in R:
        print('      %9.5f %9.5f %9.5f' % tuple(r))
    if not mirrored:
        print('   %.1f degrees from the force/torque axes of the gripper file' % angle_between(R, rot_tool))
    if spread.min() < 0.05:
        print('   CAUTION: gravity was seen from too few directions; the axes above are not determined along the '
              'missing one.')
    return k, R, b


def baseline(x, seconds=4.0):
    """The level x sits at: its median over `seconds`, taken every 0.1 s. The sensor's zero drifts
    by newtons over a session and a carried object adds its weight; a contact is what leaves this."""
    step = 50
    n = len(x) // step
    coarse = x[:n * step].reshape(n, step, -1).mean(1)
    w = max(3, int(seconds / (step * T)) | 1)
    pad = np.pad(coarse, ((w // 2, w // 2), (0, 0)), mode='edge')
    med = np.median(np.lib.stride_tricks.sliding_window_view(pad, w, axis=0), axis=-1)
    at = (np.arange(n) + 0.5) * step
    return np.stack([np.interp(np.arange(len(x)), at, med[:, k]) for k in range(x.shape[1])], 1)


def free_mask(f, a, use):
    """Samples where the force is the gripper's inertia alone: what the accelerometer does not
    explain stays within 1.5 N of its level (3 Hz low-passed). m is refitted on them, three times."""
    free = use.copy()
    m = 1.0
    fh, ah = highpass(f, 0.5), highpass(a, 0.5)
    for _ in range(3):
        m = -(fh[free] * ah[free]).sum() / (ah[free] ** 2).sum()
        left = f + m * a
        slow = np.linalg.norm(lowpass(left - baseline(left), 3.0), axis=1)
        free = use & ~dilate(slow > 1.5, 100)
        if free.sum() < 1000:
            break
    return free, m


def part4(log, use, cal, mass, com, free_given):
    """The acceleration as the follower would use it (lib/ft_core.h, AccelInertia): above 0.05 Hz,
    through a 20 Hz low-pass; the force as recorded (its 40 Hz low-pass). The mass is fitted at
    0.5-8 Hz, where the two agree; over the whole band the accelerometer's noise pulls it down."""
    print('4  The gripper\'s inertia in the force and torque (free motion)')
    k, R, b = cal
    a_raw = k * (log['ft_acc'] - b) @ R.T + G * log['ft_g']    # acceleration of the sensor, tool axes
    a_use = lowpass(highpass(a_raw, 0.05), 20.0)
    f, n = log['ft_f'], log['ft_n']
    free, _ = free_mask(f, a_use, use)
    if free_given is not None:
        free = use & free_given
    if free.sum() < 2500:
        print('   under 5 s of free motion found: nothing to fit.')
        return None

    def mid(x):
        return lowpass(highpass(x, 0.5), 8.0)
    fm, am = mid(f), mid(a_use)
    m = -(fm[free] * am[free]).sum() / (am[free] ** 2).sum()
    per_axis = [-(fm[free, i] * am[free, i]).sum() / (am[free, i] ** 2).sum() for i in range(3)]
    fh, nh, ah = highpass(f, 0.5), highpass(n, 0.5), highpass(a_use, 0.5)
    before, after = rms(fh[free]), rms((fh + m * ah)[free])
    print('   free motion: %.0f s of %.0f s linked with the sensor in use; acceleration there %.2f m/s^2 rms, 99 %% %.2f'
          % (free.sum() * T, use.sum() * T, np.sqrt((ah[free] ** 2).sum(1).mean()),
             np.percentile(np.linalg.norm(ah[free], axis=1), 99)))
    print('   inertial mass that fits at 0.5-8 Hz: %.3f kg (per axis %s; the gripper file\'s weight is %.3f kg)'
          % (m, np.round(per_axis, 2), mass))
    print('   force above 0.5 Hz, rms per axis:   as measured %s N   with m a taken out %s N   (%.2f of it left)'
          % (np.round(before, 3), np.round(after, 3), np.linalg.norm(after) / np.linalg.norm(before)))
    for name, lo in (('0.5-5 Hz', None), ('5-40 Hz', 5.0)):
        x, y = (fh, fh + m * ah)
        if lo is None:
            x, y = lowpass(x, 5.0), lowpass(y, 5.0)
        else:
            x, y = highpass(x, lo), highpass(y, lo)
        print('      %-8s  %.3f N -> %.3f N' % (name, np.linalg.norm(rms(x[free])), np.linalg.norm(rms(y[free]))))
    force_in = m * ah
    n_file = nh + np.cross(com, force_in)
    print('   torque above 0.5 Hz, rms: as measured %.4f Nm; with m a at the file\'s centre of mass %.4f'
          % (np.linalg.norm(rms(nh[free])), np.linalg.norm(rms(n_file[free]))))
    return dict(free=free, m=m, a_tool=a_use, left=np.linalg.norm(after) / np.linalg.norm(before))


def part5(log, use, mass, com, fit, now_scale):
    print('5  As joint torques for the leader (not yet times the force gain)')
    q, tau = log['q'], log['ft_tau'][:, :7]
    JL, JA, R = jacobians(q)
    g_err = np.abs(-R[:, 2, :] - log['ft_g'])[use].max()
    chk = np.einsum('nij,ni->nj', JL, np.einsum('nij,nj->ni', R, log['ft_f'])) + \
        np.einsum('nij,ni->nj', JA, np.einsum('nij,nj->ni', R, log['ft_n']))
    t_err = np.abs(chk - tau)[use].max()
    print('   kinematics check against the program\'s own numbers: gravity direction within %.1e, joint torques within '
          '%.1e Nm' % (g_err, t_err))
    if g_err > 1e-3 or t_err > 1e-3:
        print('   they do not agree: this part is skipped (another arm, or another tool frame?).')
        return
    JC = jacobians(q, com)[0]
    free, m, a_tool = fit['free'], fit['m'], fit['a_tool']  # the acceleration as the follower would use it
    # as --ft-inertia does it (ft_core::ToolInertia): two low-passes on the torque, the slow acceleration
    g_hp, g_lp = HP_OMEGA * T / (1 + HP_OMEGA * T), LP_OMEGA * T / (1 + LP_OMEGA * T)
    vel = onepole(log['dq'], g_hp)
    acc = onepole(np.vstack([np.zeros((1, 7)), np.diff(vel, axis=0) / T]), g_lp, start=0.0)
    slow = lowpass(mass * np.einsum('nij,ni->nj', JC, np.einsum('nij,nj->ni', JC, acc)), 40.0)
    now = onepole(onepole(tau, g_hp), g_lp) + now_scale * slow
    if 'ext_sent' in log:  # what the program sent for J1-J4 is minus its own result
        same = np.abs(log['ext_sent'] + now[:, :4]).max(1) < 2e-3
        print('   "as now" below is this script\'s copy of --ft-inertia %.1f: it matches what the program sent in %.0f %% '
              'of these cycles%s' % (now_scale, 100.0 * same[use].mean(),
                                     '' if same[use].mean() > 0.95 else ' (the scale was changed by key, or was off)'))
    # with the accelerometer: nothing on the torque but what it already passed
    with_acc = tau + m * np.einsum('nij,ni->nj', JC, np.einsum('nij,nj->ni', R, a_tool))
    rows = (('as measured', tau), ('as now (two low-passes)', now), ('with the accelerometer (as the follower would)', with_acc))
    for band, cut in (('0.5-5 Hz', lambda x: lowpass(highpass(x, 0.5), 5.0)), ('5-40 Hz', lambda x: highpass(x, 5.0))):
        print('   free motion, %s, rms on J1-J7 (Nm):' % band)
        base = None
        for name, x in rows:
            r = rms(cut(x)[free])
            base = r if base is None else base
            print('      %-46s %s   %.2f of measured on J1-J4' % (name, np.round(r, 3),
                                                                 np.linalg.norm(r[:4]) / np.linalg.norm(base[:4])))
    # contacts: the compensated force leaves its level and keeps rising
    left = log['ft_f'] + m * a_tool
    fc = np.linalg.norm(left - baseline(left), axis=1)
    events = []
    up = np.flatnonzero((fc[1:] >= 3.0) & (fc[:-1] < 3.0) & use[1:]) + 1
    for i in up:
        if i < 200 or i + 160 >= len(fc) or (events and i - events[-1] < 250):
            continue
        if fc[i - 110:i - 10].max() < 2.0 and fc[i:i + 100].max() >= 5.0:
            events.append(i)
    if not events:
        print('   no contact found (the compensated force leaving its level by 3 N, after 0.2 s under 2 N, and passing '
              '5 N within 0.2 s).')
        return
    late = {'as now': [], 'with the accelerometer': []}
    for i in events:
        a, e = i - 10, i + 50
        d = tau[e, :4] - tau[a, :4]
        j = int(np.argmax(np.abs(d)))
        if abs(d[j]) < 0.05:
            continue
        sg = np.sign(d[j])

        def half(x):
            y = sg * (x[a:e + 100, j] - x[a, j])
            hit = np.flatnonzero(y >= 0.5 * abs(d[j]))
            return hit[0] if len(hit) else np.nan
        h0 = half(tau)
        late['as now'].append((half(now) - h0) * T * 1e3)
        late['with the accelerometer'].append((half(with_acc) - h0) * T * 1e3)
    print('   %d contacts (the compensated force leaving its level by 3 N, after 0.2 s under 2 N, and passing 5 N within '
          '0.2 s).\n   Half of the torque a contact has after 0.1 s is reached, later than in the measured torque, by:'
          % len(events))
    for name, v in late.items():
        v = np.array(v)
        missed = int(np.isnan(v).sum())
        v = v[np.isfinite(v)]
        if len(v):
            print('      %-23s median %+.0f ms (quartiles %+.0f, %+.0f)%s'
                  % (name, np.median(v), np.percentile(v, 25), np.percentile(v, 75),
                     '; not within 0.3 s in %d' % missed if missed else ''))
    # a simple contact trigger: the force changes by 3 N within 10 ms
    minutes = free.sum() * T / 60.0
    for name, x in (('as measured', log['ft_f']), ('with m a taken out', left)):
        jump = np.concatenate([np.zeros(5, bool), np.linalg.norm(x[5:] - x[:-5], axis=1) > 3.0])
        kept, last = [], -10 ** 9
        for s0, _ in runs(jump):
            if s0 - last > 150:
                kept.append(s0)
                last = s0
        kept = np.array(kept, int)
        false = int(free[kept].sum()) if len(kept) else 0
        caught = sum(1 for i in events if len(kept) and np.abs(kept - i).min() <= 15)
        print('   a trigger on the force %s (3 N within 10 ms): fires %.1f times a minute in free motion, catches %d of '
              'the %d contacts' % (name, false / minutes if minutes > 0 else np.nan, caught, len(events)))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('file')
    p.add_argument('--tool', help='the gripper file (ft_tool.conf); default: the recording\'s --ft-tool')
    p.add_argument('--now-scale', type=float, help='--ft-inertia\'s scale for the comparison; default: the recording\'s')
    p.add_argument('--free', help='A,B: seconds of the recording that are free motion (default: found from the data)')
    p.add_argument('--write', metavar='FILE', help='write the accelerometer\'s calibration (axes, scale, offset, inertial mass) '
                   'for follower --ft-accel-cal')
    a = p.parse_args()
    log = teleop_log.load(a.file)
    print('%s\n   %s' % (a.file, log['note'][:400]))
    if 'ft_acc_new' not in log:
        print('This recording has no accelerometer columns: the follower that made it is older than --ft-accel.')
        return 1
    new = log['ft_acc_new'] > 0
    if not new.any():
        print('The accelerometer was never read in this recording: start the follower with --ft-accel or press a in '
              'its pane. If it was asked for and did not answer, the pane said so.')
        return 1
    on = np.zeros(len(new), bool)  # asked for: from a reading to the last one before a gap of 12 cycles
    for s0, e0 in runs(dilate(new, 12)):
        idx = np.flatnonzero(new[s0:e0])
        on[s0 + idx[0]:s0 + idx[-1] + 1] = True
    # before the first reading there is none (NaN): the first one stands in, outside what is used
    acc = log['ft_acc'].copy()
    first = np.flatnonzero(np.isfinite(acc).all(1))[0]
    acc[:first] = acc[first]
    log['ft_acc'] = acc
    # the recorded velocity is an encoder difference: 0.01-0.02 rad/s of grain on a joint at rest
    still = ~dilate(np.abs(lowpass(log['dq'], 10.0)).max(1) > 0.03, 50)
    part1(log, on)
    part2(log, on, still)
    tool = find_tool(log['note'], a.tool)
    if tool is None:
        print('No gripper file (--tool): parts 3 to 5 need its mass and centre of mass.')
        return 1
    mass, com, rot = read_tool(tool)
    print('   gripper: %s, %.3f kg, centre of mass %s m from the tool plate' % (tool, mass, np.round(com, 4)))
    cal = part3(log, on, still, rot)
    if cal is None:
        return 1
    state = log['state'] if 'state' in log else np.ones(len(new))
    use = on & (log['ft_use'] > 0.99) & (state == 1)
    use &= ~dilate(~on, 500)  # the filters below settle for a second after it comes on
    if use.sum() < 5000:
        print('Under 10 s linked with the sensor in use and the accelerometer read: parts 4 and 5 need more.')
        return 1
    free_given = None
    if a.free:
        lo, hi = [float(x) for x in a.free.split(',')]
        t = log['t'] - log['t'][0]
        free_given = (t >= lo) & (t <= hi)
    fit = part4(log, use, cal, mass, com, free_given)
    if fit is None:
        return 1
    part5(log, use, mass, com, fit, a.now_scale if a.now_scale is not None else option(log['note'], '--ft-inertia', 1.0))
    if a.write:
        k, R, b = cal
        with open(a.write, 'w') as out:
            out.write('# The accelerometer in the follower\'s force/torque sensor (follower --ft-accel-cal; lib/ft_core.h, AccelCal).\n')
            out.write('# Fitted by scripts/ft_accel_check.py from %s\n' % os.path.basename(a.file))
            out.write('# specific force on the sensor, tool axes, m/s^2: scale * rot * (reading - bias)\n')
            out.write('scale = %.5f\n' % k)
            out.write('mass = %.4f      # kg: the inertial mass that fits at 0.5-8 Hz in free motion (weight\'s mass in the gripper file: %.4f)\n'
                      % (fit['m'], mass))
            for i, ax in enumerate('xyz'):
                out.write('bias_%s = %.5f\n' % (ax, b[i]))
            out.write('# its axes in the tool frame, v_tool = rot v_accelerometer (a mirror image of a rotation when it reports gravity minus acceleration)\n')
            for i, ai in enumerate('xyz'):
                for j, aj in enumerate('xyz'):
                    out.write('rot_%s%s = %.6f\n' % (ai, aj, R[i, j]))
        print('Wrote %s' % a.write)
    print('Read with care: free motion is found from the data unless --free is given, and the comparison "as now" '
          'assumes --ft-inertia stayed at %.1f for the whole recording.'
          % (a.now_scale if a.now_scale is not None else option(log['note'], '--ft-inertia', 1.0)))
    return 0


if __name__ == '__main__':
    sys.exit(main())
