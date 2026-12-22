# Calibration

`wam cal` shows when each arm was calibrated and what has to be redone. Start
there: usually nothing has to be.

```
Follower  (~/wam-cable-teleop/config/follower-slax-skid-ft)
  tension  06 Dec 2026 15:52   tension_20261206_214630.log
  zero     06 Dec 2026 16:06   calibration_data/wam7w/zerocal.conf
  gravity  06 Dec 2026 16:25   calibration_data/wam7w/gravitycal.conf
  gripper  06 Dec 2026 16:59   ft_tool.conf
  model    07 Dec 2026 14:25   ~/wam-cable-teleop/src/lib/cable_params_follower.h
  Nothing has to be redone.
```

## When to redo what

Each calibration is measured on top of the one before it. When you redo one,
redo everything below it.

| | Command | It measures | Redo it when |
| --- | --- | --- | --- |
| 1 | `wam cal tension follower` | nothing: it takes up slack in the cables | a cable is loose, or was replaced |
| 2 | `wam cal zero ARM` | the angle of each joint at its marks | after 1, or when the marks do not line up at zero |
| 3 | `wam cal gravity ARM` | the torques that hold the arm up | after 2, or when something is fixed to the arm or taken off |
| 4 | `wam cal gripper` | the gripper's weight, for the force sensor (follower only) | after 2, or when the gripper changes |
| 5 | `wam cal excite`, `slow`, `fit`, `model` | friction and inertia, the "dynamics model" | after 3 |

ARM is `leader` or `follower`.

**The arm moves by itself in all of these.** Clear everything out of its reach
and hold the E-stop. Every command first says what the arm will do, and waits
for Enter. The arm starts at [home](running.md), in Shift-Idle; press
Shift-Activate when the program asks. Afterwards the arm is held where it is:
**it sinks when you press Shift-Idle**, so have a hand on it. The slow runs end
in the working pose, not at home.

## 1. Tension

The follower's cables stretch over time. Each joint goes to near its stops,
the motor pulls the slack in, and the joint sweeps its whole range five times.
Without names it does J1 to J4. For the wrist's cables, name J5 and J6
(`wam cal tension follower 5 6`); they need the gripper off or its cable freed.
J7 cannot be tensioned this way.

How hard it pulls is `tens_default` in
`config/follower-slax-skid-ft/autotension.conf`. The log is in
`workspace/calibration_logs/`.

## 2. Zero

The arm goes to a pose for one joint at a time and tells you what to line up,
for example "the J1 scribe marks are aligned". Turn the joint with the arrow
keys: left and right choose the digit, up and down change it. Enter records
it and goes on to the next joint.

- The last two or three joints are the wrist. Look at the marks from straight
  on; a degree matters.
- For the follower's J6, line the tool plate up square to the forearm, not
  level to the room.
- The leader's J5 is locked. Its step only asks you to confirm.
- From now on the arm has to be at home, within a few degrees, whenever it is
  switched on.

## 3. Gravity

The arm goes through 9 poses (follower) or 25 (leader) all around its base and
measures what it takes to hold each one. Do not touch it. Have on the arm
exactly what will be on it later: the gripper, its cable, the handle.

## 4. Gripper weight

The force sensor also feels the gripper's own weight. The follower turns the
empty gripper through 15 wrist poses in a minute and a half and fits its mass
and centre of mass. If the fit is poor nothing is written, and it says why.

**With and without the gripper.** When gravity and gripper weight are both
done, keep them under a name, and switch between the sets:

```bash
wam cal save follower gripper-on
wam cal use follower gripper-off      # before working without the gripper
wam cal use follower gripper-on       # before the teleop
```

A saved set only fits the zero calibration it was made with. After a new zero,
`wam cal use` refuses the old ones.

## 5. Dynamics model

What it takes to move the arm: inertia, and above all the friction of the
cables. The force channels depend on it. Record on one day, with the arm warm:

```bash
wam cal excite follower warmup        # fast run, 60 s. Only to warm the arm up
wam cal excite follower 1
wam cal excite follower 2
wam cal excite follower 3
wam cal slow follower                 # slow friction runs, A and B, 30 min each
wam cal runs follower                 # what there is, and what will be used
wam cal fit follower                  # fits, and prints a report
wam cal model follower                # puts the new model in the code
wam build
```

The slow runs turn each joint slowly back and forth, where friction shows
best. They end with the two motors of J2 and J3 one at a time, because those
two joints share their motors.

`wam cal fit` changes nothing in the teleop. Read its last lines before you go
on; [ident/README.md](../ident/README.md) says what the numbers should look
like and how to go back to an older model.

## Where the files are

`wam files` prints the full paths.

| | Leader, in `workspace/config/wam8g/` | Follower, in `config/follower-slax-skid-ft/` |
| --- | --- | --- |
| zero | `calibration_data/wam8g/zerocal.conf` | `calibration_data/wam7w/zerocal.conf` |
| gravity | `calibration_data/wam8g/gravitycal.conf` | `calibration_data/wam7w/gravitycal.conf` |
| gripper weight | | `ft_tool.conf` |
| when each was done | `calibrations.txt` | `calibrations.txt` |
| saved sets | `saved/` | `saved/` |
| poses the arm goes to | `calibration.conf` | `calibration.conf` |
| dynamics model | `src/lib/cable_params_leader.h` | `src/lib/cable_params_follower.h` |

Zero, gravity and gripper weight keep the older ones beside the new one, as
`.1` (the one before), `.2` and so on. All of these files are in git: commit
them after a calibration. To go back, check out the arm's whole folder and its
model from that commit, never one file alone, and run `wam build`.

## Rarely needed

- `wam cal j6`: how hard the leader's J6 is to turn, for `--j6-friction` in
  `wam_settings.sh`. After work on that wrist.
- `scripts/ft_accel_check.py`: the accelerometer in the force sensor, written
  to `ft_accel.conf`. Only for another sensor.
