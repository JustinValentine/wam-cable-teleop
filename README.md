# wam-cable-teleop

Runs two Barrett WAM arms as a teleoperation pair. You hold the leader, the
follower copies it, and you feel what the follower's gripper touches.

- **Leader:** a 4-DOF WAM with a three-joint haptic wrist (the "wam8g").
- **Follower:** a 7-DOF WAM with a force/torque sensor and a Robotiq gripper.

Each arm has its own program, `leader_wam8g` and `follower`, running a 500 Hz
control loop. They send each other one small UDP packet per cycle. Both run in
a Docker container; a script called `wam` starts, stops, builds and calibrates
everything.

## Where to start

| You want to | Read |
| --- | --- |
| set up a new computer | [docs/install.md](docs/install.md) |
| run the arms | [docs/running.md](docs/running.md) |
| change a gain, an option or the code, and rebuild | [docs/changing-things.md](docs/changing-things.md) |
| calibrate an arm | [docs/calibration.md](docs/calibration.md) |
| understand the two libbarretts | [docs/two-libbarretts.md](docs/two-libbarretts.md) |
| understand the controller | [docs/controllers.md](docs/controllers.md) |

Also: [the force/torque sensor](docs/force-torque-sensor.md),
[the gripper](docs/gripper.md) and
[the dynamics fit](ident/README.md).

## In short

```bash
wam check      # is the computer ready, and what is missing
wam teleop     # start
wam stop       # end
wam files      # where the settings, calibrations, code and recordings are
wam            # every command
```

## Safety

These programs move two robot arms. `l` in an arm's pane and every `wam cal`
step that measures something move an arm by themselves. Keep people and
things out of reach and hold the E-stop. The software never switches an arm
on: you do that with Shift-Activate on the pendant.

## Credits and license

Extends WAM_Teleop by Amir Noohian and Dylan Miller
([Noohian et al., 2026](https://arxiv.org/abs/2607.01201)). The 30-parameter
rigid-body models follow the physically feasible identification of Sousa and
Cortesão.

BSD 3-Clause, see [LICENSE](LICENSE). The arm programs link against
libbarrett, which is GPL-3.0.
