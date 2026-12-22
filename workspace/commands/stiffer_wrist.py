#!/usr/bin/env python3
"""Stiffer position gains for the last three joints in a copy of an arm's
configuration, for the zero calibration only (commands/cal.sh).

The zero calibration runs without gravity compensation and records where each
joint stopped. At the teleop's gains the wrist stops short of a small step.

    stiffer_wrist.py wam7w.conf "50 50 8" "5 5 2" "1.5 1.5 0.5"      (kp, ki, integral limit)
"""
import re
import sys

path, new = sys.argv[1], dict(zip(("kp", "ki", "integrator_limit"), (a.split() for a in sys.argv[2:])))
if sorted(new) != ["integrator_limit", "ki", "kp"] or any(len(v) != 3 for v in new.values()):
    sys.exit(__doc__)
lines = open(path).read().split("\n")
start = next(i for i, l in enumerate(lines) if re.match(r"\s*joint_position_control\s*:", l))


def find(key):
    for i in range(start, len(lines)):
        if re.match(r"\s*};", lines[i]):
            return None, None
        m = re.match(r"(\s*)(%s)(\s*=\s*\()([^)]*)(\).*)" % key, lines[i])
        if m:
            return i, m
    return None, None


if find("integrator_limit")[0] is None:
    # J1-J4 get their torque limits: a zero would switch their integral action off
    i, m = find("ki")
    lines.insert(i + 1, m.group(1) + "integrator_limit = (" + find("control_signal_limit")[1].group(4) + ");")
for key in ("kp", "ki", "integrator_limit"):
    i, m = find(key)
    values = [x.strip() for x in m.group(4).split(",")]
    values[-3:] = new[key]
    lines[i] = m.group(1) + key + m.group(3) + ", ".join(values) + m.group(5).split("#")[0].rstrip()
    print("for this calibration: %-16s (%s)" % (key, ", ".join(values)))
open(path, "w").write("\n".join(lines))
