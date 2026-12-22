# The dynamics model of each arm

The controller needs to know what torque an arm takes to hold itself up, to
speed up and to turn against the friction of its cables. This folder fits that
model from recordings of the arm moving alone.

Fit again after the arm's zero or gravity calibration, after its cables are
tensioned, or when something is fixed to it or taken off.

## Set-up

The lab's Docker container has everything. On another computer, with the
recordings copied there (needs Python 3.8 or newer, g++ and Eigen):

```bash
cd ident
python3 -m pip install --upgrade pip
python3 -m pip install -r requirements.txt
```

## Steps

ARM is `leader` or `follower`. The arm moves by itself in steps 1 and 2.

| | Command | What it does |
| --- | --- | --- |
| 1 | `wam cal excite ARM warmup`, then `1`, `2`, `3` | fast runs, 60 s each. The first only warms the arm up |
| 2 | `wam cal slow ARM` | two slow runs, A and B, about 30 minutes each |
| 3 | `wam cal runs ARM` | lists the recordings and which ones count |
| 4 | `wam cal fit ARM` | fits the model and prints a report. The teleop does not change |
| 5 | `wam cal model ARM` | puts the newest model in the code |
| 6 | `wam build` | builds it in |

Without `wam`, in this folder: `python3 -m cable_ident runs|fit|install ARM`.

## Reading the report

The last lines give a verdict, and what to do if something looks wrong.

* **Torque the model does not explain**: 0.2 to 0.6 N m on the fast runs is
  normal. If the installed model has much more, it no longer fits the arm.
* **Friction when sliding**: about 1.9, 2.6, 1.8 and 0.9 N m on J1 to J4. It
  rises when the cables are tensioned.
* **Base tilt**: how far the base is from level. One or two degrees is normal.

To leave a recording out, name the ones to use: `wam cal fit ARM FILE FILE ...`.

## Going back to an older model

Every fit is kept in `ident/models/`, named after the arm and the time. Install
an older one by name, then build:

```bash
wam cal model follower follower_20261207_1425
wam build
```

## Files

| | |
| --- | --- |
| `excitation/` in the workspace | recordings and the slow trajectories |
| `calibrations.txt` in the arm's configuration folder | when the arm was calibrated and which model is installed |
| `ident/models/` | every fitted model |
| `src/lib/cable_params_ARM.h` | the installed model. Written by step 5, not by hand |
| `ident/cable_ident/arms.py` | names and folders of the two arms |

How the model and the fit work: [METHOD.md](METHOD.md).
