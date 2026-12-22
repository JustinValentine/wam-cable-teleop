# Changing things

## What needs a rebuild

| You changed | Then |
| --- | --- |
| `workspace/wam_settings.sh` | nothing: start again with `wam teleop` |
| a `.conf` file of an arm (position gains, CAN port, calibration) | nothing: start again |
| `config/robotiq_nav_controller.yaml` (gripper speeds, buttons) | nothing: start again |
| anything in `src/`, including a new dynamics model | `wam build` |
| one of the libbarretts, in `workspace/libraries/` | `wam build leader-library` or `wam build follower-library` |

Many values can be tried while the arms run, with a key in the arm's pane
([running.md](running.md)). A value that works goes into `wam_settings.sh`.

## Rebuilding

```bash
wam build         # compile the arm programs
wam test          # check them without a robot
wam teleop        # the new programs run
```

- If it does not compile, `wam build` shows the first errors, and the programs
  from before stay in place.
- If the new version is worse, `wam build undo` puts the old programs back.
  Your code stays as you left it. Again goes back one build further, up to five.
- It refuses to build while an arm is in use, because compiling takes time
  from the control loops.

You edit the files on the computer as usual. The container sees the same
files; there is no need to go into it.

## Settings

`workspace/wam_settings.sh` has one line per option for each arm, with a
comment. Put a `#` in front of a line to leave it out. The program then uses
its own default, and for the lines marked `*` that is not "off".
`wam options leader` and `wam options follower` list every option there is.
`wam settings` shows what the last session ran with.

The position gains of the arms are in four places:

| Gains | File | Rebuild |
| --- | --- | --- |
| leader J1-J4 | `src/lib/wam8g_teleop.h` (`ARES_KP`, `ARES_KD`) | yes |
| leader wrist J6-J8 | `workspace/config/wam8g/wam8g.conf`, `joint_position_control` | no |
| follower J1-J6 | `config/follower-slax-skid-ft/wam7w.conf`, `joint_position_control` | no |
| follower J7 | `--j7-gain` in `wam_settings.sh` | no |

Keep J1-J3 the same on both arms, or the force you feel is no longer the force
the follower applies.

## Which file does what

Everything is in `src/lib/`. The formulas are in
[controllers.md](controllers.md).

**The core**

| To change | File |
| --- | --- |
| the control law: how the force channels and the compensation add up | `teleop_law.h` |
| the leader's control cycle, start to end | `leader_wam8g.h` |
| the follower's control cycle | `follower.h` |
| how the torque from outside is estimated | `estimator_core.h` |
| the dynamics model: gravity, inertia, cable friction | `cable_drive_model.h` |
| which share of the friction is compensated, and when | `cable_drive_dynamics.h` |
| the model's numbers | `cable_params_leader.h`, `cable_params_follower.h`: written by `wam cal model`, not by hand |

**Contact and the wrist**

| To change | File |
| --- | --- |
| the force sensor: filter, limits, weight, contact detection | `ft_core.h` |
| stiffer in contact | `contact_gains.h` |
| the click at a touch | `contact_pulse.h` |
| the guard against a swing that the force channel feeds | `feed_guard.h` |
| the follower's wrist friction | `wrist_friction_model.h` |
| how the two wrists are mapped to each other | `wam8g_wrist_map.h` |
| scaling a carried weight to the handle | `hand_reflect.h` |
| carrying the operator's arm | `arm_support.h` |

**Around it**

| To change | File |
| --- | --- |
| the packet between the arms | `teleop_link.h` |
| what is recorded | `teleop_recorder.h`, read by `scripts/teleop_log.py` |
| when the teleop stops by itself | `safety_watch.h` |
| the start pose | `wam8g_teleop.h` |
| the gripper | `robotiq_teleop_core.h` |

Options and keys are read in `src/leader_wam8g.cpp` and `src/follower.cpp`.
To add an option, look for one that is like it (for example `--force-notch`)
and follow it through the file.

Most files in `src/lib/` do not need libbarrett, and each has a test in
`test/` that runs without a robot. Add to it when you change something.

## Changing something safely

1. Change one thing. Commit or note what it was before.
2. `wam build` and `wam test`.
3. First session: grippers empty, one hand on the leader, the other on the
   E-stop. Free motion first, then a light touch, then a firm press.
4. If it feels wrong: `wam pp on` takes both arms to plain position coupling.
5. `wam log` checks the timing afterwards.
