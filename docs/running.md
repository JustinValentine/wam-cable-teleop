# Running the teleop

## Start a session

1. Switch the arms' power on and release both E-stops. Put each arm at home
   and press Shift-Idle on its pendant (the hand-held box with the E-stop).
   The follower's force sensor only starts in Idle.

   Home is the folded pose: J1 and J3 centred, the upper arm leaning back on
   its stop, the elbow folded all the way, the follower's wrist straight.
2. `wam teleop`. The terminal splits into panes: the leader, the follower,
   and small ones for ROS and the gripper. Click a pane to type in it.
3. Shift-Activate each arm when its pane asks: the leader first.
4. In each arm's pane type `l` and Enter. **The arm moves to its start pose by
   itself.** The follower then zeroes its force sensor, so keep the gripper
   empty and touch nothing.
5. At `Press [Enter] to link` press Enter in each pane. When both say
   `Linked with remote WAM` you are teleoperating.

The navigation controller:

| Button | What it does |
| --- | --- |
| L2, L1 | close, open the gripper |
| stick | turns the follower's J7 |
| cross, held | zeroes the force sensor. Nothing may touch the gripper |
| circle | the leader carries your arm: 12 N, each tap 4 N more. Hold it for off. **Only with your arm strapped in: it lifts by itself** |
| L1 + circle, held 1 s | activates the gripper, once after its power came on. Its fingers run through their whole travel and drop what they hold |

## End a session

1. While still linked, open the gripper and bring the arms low, near home.
   **An arm sinks when it goes to Idle.**
2. `x` in each arm's pane. Or leave the panes with Ctrl-b and then d, and type
   `wam stop`.
3. Shift-Idle each arm when its program asks, with a hand on it. The programs
   wait for that before they exit.
4. If one is stuck: Ctrl-C while it waits, or `wam stop --force`. A killed
   program stops controlling its arm, so Shift-Idle or E-stop that arm first.

`wam` alone lists every command.

## Keys in the arm panes

Type the key, then Enter. Most ask for a value and show the one in use. Values
set this way last until the program exits; to keep one, put it in
`wam_settings.sh`.

The ones you need:

| Key | What it does |
| --- | --- |
| `l` | go to the start pose, then link. Again: the force channels off; the arm still follows the other one |
| `p` | plain position coupling on both arms, and back |
| `c` | the force channels off on both arms, and back |
| `z` | follower: zero the force sensor. Nothing may touch the gripper |
| `x` | end. Then Shift-Idle the arm |

For tuning:

| Key | Leader | Follower |
| --- | --- | --- |
| `g` | force gain, J1-J4 | mark a contact again when it grows |
| `w` | wrist: force gain, deadband, torque limit, damping | share of the wrist friction model |
| `k` | stiffness and damping in contact | the same. Keep both arms alike |
| `m` | shares of friction and inertia compensated | the same |
| `t` | one joint's position gain (first set both factors of `k` to 1) | the same |
| `o`, `O` | click at a touch, and its smallest size | sending touches, and the fast trigger |
| `v`, `V` | texture: gain, and share per joint | sending the texture |
| `h`, `H` | scaling of a carried weight | hits let through, and their twist |
| `F` | J4's force above 2 Hz | |
| `G`, `D` | feed guard, and J7's damping in contact | |
| `f` | J6 friction | local force term |
| `s` | force carrying your arm, N | |
| `i`, `a`, `A`, `L` | | how the gripper's inertia is taken out of the sensor |
| `j` | | the leader's J8 on top of the stick |

## If something goes wrong

| Symptom | What to do |
| --- | --- |
| Buzzing, swinging, or it feels wrong | `wam pp on`. If it is violent, E-stop |
| A steady push with nothing touching | hands off the gripper, then `wam ft-zero`. The sensor drifts |
| A joint buzzes or creeps by itself | lower that arm's friction share with `m` |
| A carried weight feels too heavy at the wrist | leader pane, `h` then `1` |
| The follower does not find the force/torque sensor | it was not in Idle when its program started. `wam stop`, Shift-Idle it, start again |
| "The leader is not active ... teleop stopped" | a fault, E-stop or Idle on one arm. The other arm holds. `wam stop`, then `wam teleop` |
| An arm drops to Idle in a fast move | velocity fault. Limits: leader 4 rad/s per joint, follower 3 m/s. Restart the session |
| A CAN interface is down | `wam teleop` brings it up and asks for the sudo password |
| An arm's pane finds no pucks, or never asks for Shift-Activate | is its power on, the E-stop released, the CAN cable in? `wam check` |
| The gripper does not react | `wam gripper status` says what it is waiting for |
| "An arm is in use" | another program runs an arm, in or out of the container. The message names it |
| "Calibration: ..." at the start | [calibration.md](calibration.md). It is safe to look before you say yes |

## What the programs do for safety

* From the first link, each program stops the teleop when its own arm leaves
  ACTIVE (`lib/safety_watch.h`). The stopped side sends nothing more, the
  other side's link times out within 20 ms, and it holds. Restart both
  programs to link again.
* Each program sets its safety module's velocity limit at start-up: 4 rad/s
  per joint on the leader, 3 m/s Cartesian on the follower.
  `--velocity-limit` changes it.
* After `x`, Ctrl-C or SIGTERM a program holds its arm and waits for
  Shift-Idle before it exits (`lib/clean_exit.h`).

## Recordings

With `RECORD=native` each arm program writes a file per session into
`workspace/teleop_logs/`, for example `teleop_20261210_180416_leader.tlog`, one
row per cycle: joint state, the three parts of the commanded torque, the
reference used, the external torques, link timing and the sensor's readings.

```bash
ls -t workspace/teleop_logs                  # newest first
wam log                                      # columns and timing of the last session
wam log workspace/teleop_logs/teleop_20261210_180416_leader.tlog --npz leader.npz
```

The last one turns a recording into a numpy file. What each pane printed is in
`workspace/pane_logs/`.
