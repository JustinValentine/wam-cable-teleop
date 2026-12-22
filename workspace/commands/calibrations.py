#!/usr/bin/env python3
"""When each arm was calibrated, and whether anything has to be redone.

Every arm's configuration folder has a calibrations.txt. `wam cal` adds a line
to it for each calibration; the last line of a kind is the one in use:

    date  time  kind  hash of the file  file  (note)

    calibrations.py status  ARM FOLDER HEADER [PROGRAM]
    calibrations.py check   ARM FOLDER HEADER      only what is wrong; exit 1 if anything
    calibrations.py add     ARM FOLDER KIND FILE [NOTE]
    calibrations.py save    ARM FOLDER NAME        keep the calibrations in use under a name
    calibrations.py use     ARM FOLDER NAME        put a saved set back
    calibrations.py saved   ARM FOLDER             list the saved sets
"""
import datetime
import hashlib
import os
import shutil
import sys

KINDS = ["tension", "zero", "gravity", "gripper", "model"]
# what each one is measured on top of: a newer one of these makes it out of date
NEEDS = {"zero": ["tension"], "gravity": ["zero"], "gripper": ["zero"], "model": ["zero", "gravity"]}
REDO = {"zero": "wam cal zero {arm}", "gravity": "wam cal gravity {arm}", "gripper": "wam cal gripper",
        "model": "record new runs and fit them (docs/calibration.md, step 5)"}
DATA = {"leader": "calibration_data/wam8g", "follower": "calibration_data/wam7w"}


def digest(path):
    with open(path, "rb") as f:
        return hashlib.sha1(f.read()).hexdigest()[:8]


def read(folder):
    """The line in use of each kind: {kind: (date, hash, file, note)}."""
    now = {}
    path = os.path.join(folder, "calibrations.txt")
    if os.path.exists(path):
        for line in open(path):
            part = line.split("#")[0].split(None, 5)
            if len(part) >= 5:
                date = datetime.datetime.strptime(part[0] + " " + part[1], "%Y-%m-%d %H:%M")
                now[part[2]] = (date, part[3], part[4], part[5].strip() if len(part) > 5 else "")
    return now


def append(folder, date, kind, file_hash, name, note=""):
    line = "%s  %-7s  %s  %s  %s" % (date.strftime("%Y-%m-%d %H:%M"), kind, file_hash, name, note)
    with open(os.path.join(folder, "calibrations.txt"), "a") as f:
        f.write(line.rstrip() + "\n")


def path_of(arm, folder, header, kind):
    return {"zero": os.path.join(folder, DATA[arm], "zerocal.conf"),
            "gravity": os.path.join(folder, DATA[arm], "gravitycal.conf"),
            "gripper": os.path.join(folder, "ft_tool.conf"),
            "model": header}.get(kind)


def problems(arm, folder, header):
    now, out = read(folder), []
    if not now:
        return ["no calibration has been recorded in %s/calibrations.txt" % folder]
    for kind in KINDS:
        if kind == "tension" or (arm == "leader" and kind == "gripper"):
            continue
        if kind not in now:
            out.append("no %s calibration yet: %s" % (kind, REDO[kind].format(arm=arm)))
            continue
        date, known, _, _ = now[kind]
        path = path_of(arm, folder, header, kind)
        if not os.path.exists(path):
            out.append("%s is missing" % path)
        elif known.strip("-") and digest(path) != known:
            out.append("the %s file is not the one recorded in calibrations.txt: %s" % (kind, path))
        newer = [n for n in NEEDS[kind] if n in now and now[n][0] > date]
        if newer:
            hint = REDO[kind].format(arm=arm)
            sets = saved_sets(arm, folder)
            if kind == "model" and newer == ["gravity"] and sets:
                hint = "`wam cal use %s %s` puts back the one it was fitted with, or " % (arm, sets[0]) + hint
            out.append("the %s is older than the %s calibration: %s" % (kind, " and ".join(newer), hint))
    return out


def status(arm, folder, header, program=None):
    now = read(folder)
    print("%s  (%s)" % (arm.capitalize(), short(folder)))
    for kind in KINDS:
        if kind in now:
            date, _, name, note = now[kind]
            where = path_of(arm, folder, header, kind)
            print("  %-8s %s   %s%s" % (kind, date.strftime("%d %b %Y %H:%M"),
                  os.path.relpath(where, folder) if where and kind != "model" else short(where) if where else name,
                  "   (%s)" % ", ".join(x for x in (name if kind == "model" else "", note) if x)
                  if note or kind == "model" else ""))
        elif not (arm == "leader" and kind in ("gripper", "tension")):
            print("  %-8s never" % kind)
    found = problems(arm, folder, header)
    if program and os.path.exists(header) and os.path.exists(program) and \
            os.path.getmtime(header) > os.path.getmtime(program):
        found.append("the model is newer than the %s's program: wam build" % arm)
    for p in found:
        print("  ! " + p)
    if not found:
        print("  Nothing has to be redone.")
    return found


def short(path):
    home = os.path.expanduser("~")
    path = os.path.realpath(path)
    return "~" + path[len(home):] if path.startswith(home + os.sep) else path


def saved_sets(arm, folder):
    """Saved sets made with the zero calibration in use."""
    root = os.path.join(folder, "saved")
    zero = path_of(arm, folder, None, "zero")
    out = []
    for name in sorted(os.listdir(root), reverse=True) if os.path.isdir(root) and os.path.exists(zero) else []:
        try:
            if open(os.path.join(root, name, "zero")).read().strip() == digest(zero):
                out.append(name)
        except OSError:
            pass
    return out


def save(arm, folder, name):
    where, now = os.path.join(folder, "saved", name), read(folder)
    os.makedirs(where, exist_ok=True)
    lines = []
    for kind in ("gravity", "gripper"):
        path = path_of(arm, folder, None, kind)
        if kind in now and os.path.exists(path):
            shutil.copyfile(path, os.path.join(where, os.path.basename(path)))
            lines.append("%s %s\n" % (kind, now[kind][0].strftime("%Y-%m-%d %H:%M")))
    with open(os.path.join(where, "zero"), "w") as f:
        f.write(digest(path_of(arm, folder, None, "zero")) + "\n")
    with open(os.path.join(where, "dates"), "w") as f:
        f.writelines(lines)
    print("Saved as %s: %s." % (name, ", ".join(l.split()[0] for l in lines)))


def use(arm, folder, name):
    where = os.path.join(folder, "saved", name)
    if not os.path.isdir(where):
        sys.exit("No saved set %s. There are: %s" % (name, ", ".join(sorted(
            os.listdir(os.path.join(folder, "saved")))) if os.path.isdir(os.path.join(folder, "saved")) else "none"))
    if open(os.path.join(where, "zero")).read().strip() != digest(path_of(arm, folder, None, "zero")):
        sys.exit("%s was made with another zero calibration, so it does not fit this arm any more. Nothing was changed."
                 % name)
    for line in open(os.path.join(where, "dates")):
        kind, day, time = line.split()
        path = path_of(arm, folder, None, kind)
        temporary = path + ".new"
        shutil.copyfile(os.path.join(where, os.path.basename(path)), temporary)
        os.replace(temporary, path)
        append(folder, datetime.datetime.strptime(day + " " + time, "%Y-%m-%d %H:%M"), kind, digest(path),
               os.path.basename(path), "saved set " + name)
        print("%-8s now the one of %s %s" % (kind, day, time))
    if not os.path.exists(os.path.join(where, "ft_tool.conf")) and arm == "follower":
        print("This set has no gripper weight: set GRIPPER=no and --ft log in wam_settings.sh for it.")


def main():
    if len(sys.argv) < 4 or sys.argv[2] not in DATA:
        sys.exit(__doc__)
    what, arm, folder, rest = sys.argv[1], sys.argv[2], sys.argv[3], sys.argv[4:]
    if what == "status":
        status(arm, folder, *rest)
    elif what == "check":
        found = problems(arm, folder, *rest)
        for p in found:
            print("%s: %s" % (arm, p))
        sys.exit(1 if found else 0)
    elif what == "add":
        append(folder, datetime.datetime.now(), rest[0], digest(rest[1]) if os.path.exists(rest[1]) else "-" * 8,
               os.path.basename(rest[1]), rest[2] if len(rest) > 2 else "")
    elif what == "save":
        save(arm, folder, rest[0])
    elif what == "use":
        use(arm, folder, rest[0])
    elif what == "saved":
        print("\n".join(saved_sets(arm, folder)))
    else:
        sys.exit(__doc__)


if __name__ == "__main__":
    main()
