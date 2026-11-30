# Controllers

What runs on each arm. File names are relative to `src/`.

Both programs run one control cycle every 2 ms and exchange one UDP packet per
cycle (`lib/teleop_link.h`): joint positions, joint velocities, the external
torque, the sample time and a few flags.

## 1. The torque on each arm

    tau = tau_gravity + tau_PID + u

| Term | What it is | Where |
| --- | --- | --- |
| `tau_gravity` | gravity compensation from the arm's gravity calibration | libbarrett |
| `tau_PID` | joint-space PID that makes this arm's joints follow the other arm's: the position coupling | libbarrett's `jpController`; reference and gains are set here (section 2) |
| `u` | the law's feedforward: force channel and dynamics compensation | `lib/teleop_law.h`, `lib/leader_wam8g.h`, `lib/follower.h` |

There is no task-space or null-space control. Every joint of one arm is coupled
to the matching joint of the other. The only Jacobian used is the follower's,
to turn the sensor's wrench into joint torques.

## 2. Position coupling

One PID per joint:

    e    = q_ref - q
    I   += ki * T * e_previous            (limited)
    tau  = kp * e + I + kd * (e - e_previous) / T     (limited)

`q_ref` is the other arm's joint position from the latest packet.

* `--reference age`: `q_ref = q_other + age * dq_other`, where `age` is the
  time since the other arm sampled its joints, at most 6 ms
  (`teleop_law::agedReference`). Without it the reference is held and the
  coupling drags by `kp * age` per rad/s.
* The wrists are mapped joint to joint relative to the sync pose
  (`lib/wam8g_wrist_map.h`): wam8g J6 to follower J5, J7 to J6 (reversed), J8
  to J7. The wam8g's J5 is a passive pin and is never commanded.
* If no packet arrives for 20 ms the link is dropped and each arm holds.

Gains (N m/rad, N m s/rad). The integral gains are zero with `--ki-scale 0`
and `ki = 0` in the follower's configuration.

| Leader (wam8g) | J1 | J2 | J3 | J4 | J6 | J7 | J8 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| kp | 750 | 1000 | 400 | 200 | 20 | 10 | 10 |
| kd | 10 | 8 | 3.3 | 1.2 | 0.1 | 0.1 | 0.1 |
| limit (N m) | 50 | 80 | 50 | 30 | 5 | 5 | 5 |

| Follower | J1 | J2 | J3 | J4 | J5 | J6 | J7 |
| --- | --- | --- | --- | --- | --- | --- | --- |
| kp | 750 | 1000 | 400 | 200 | 20 | 10 | 8 |
| kd | 10 | 8 | 3.3 | 0.8 | 0.5 | 0.5 | 0.05 |
| limit (N m) | 50 | 80 | 50 | 30 | 5 | 5 | 5 |

The leader's J1-J4 gains are compiled in (`lib/wam8g_teleop.h`). Its wrist
gains come from `workspace/config/wam8g/wam8g.conf`, the follower's from
`config/follower-slax-skid-ft/wam7w.conf`.

## 3. The law, J1-J4

`teleop_law::compute`:

| Law | `u` | |
| --- | --- | --- |
| `u1` | 0 | position-position |
| `u2` | dyn - grav | plus dynamics compensation |
| `u4` | -g ext_other + dyn - grav | four-channel: plus the force channels |
| `u6` | u4 - 0.15 (ext_other + ext_own) | four-channel with local force feedback |

* `g` is `--force-gain` (0.5 if not given; four comma-separated values set
  J1-J4 separately).
* `ext_other` is the other arm's external torque from the packet. It fades in
  over 2 s after both arms are linked. `--force-notch 35` notches it at 35 Hz
  (Q 0.7); without it the pair rings at 30-43 Hz.
* `ext` is defined as commanded torque minus model torque, which is minus the
  torque from outside. So `-g * ext_other` pushes this arm the way the other
  arm is being pushed.
* `dyn - grav` is this arm's dynamics compensation (section 6), replacing
  libbarrett's gravity torque by the fitted model's.

The mode can be switched while linked, on both arms at once
(`lib/teleop_mode.h`). Each arm fades its law's terms over 1 s.

| Mode | Key | Launcher | Law |
| --- | --- | --- | --- |
| full | `c` or `p` again | `wam 4c on`, `wam pp off` | as started |
| force channels off | `c` | `wam 4c off` | u2 |
| position-position | `p` | `wam pp on` | u1 |

## 4. External torque from the model

    ext = (u + tau_gravity + tau_PID) - tau_model(q, dq, ddq)

`lib/dynamic_external_torque.h`. The acceleration is the joint velocity through
a first-order high-pass (25 rad/s) and a low-pass (50 rad/s), so the model's
inertial torque is limited to a few hertz.

* `--model cable`: `tau_model` is the cable-drive model
  (`lib/cable_drive_model.h`): a rigid body with 22 base parameters, rotor
  inertia, viscous friction at the motors, and cable friction as
  spring-and-slider (Jenkins) elements driven by motor position, six per motor
  and six each on J2 and J3. Parameters: `lib/cable_params_wam8g.h` for the
  leader, `lib/cable_params_slax_20261112.h` or `lib/cable_params_zeus_hand.h`
  for the follower. See `ident/README.md`.
* `--model legacy` (default): `tau_model = W(q, dq, s ddq) beta`
  (`lib/estimator_systems.h`, regressor in `lib/regressor_W.h`) with 30
  parameters: gravity, Coriolis, viscous friction and a share `s` of the
  inertial torque (0 on the leader, 0.25 on the follower). No Coulomb
  friction, because its sign chatters at rest.

The leader sends its `ext` for J1-J4 to the follower.

## 5. Force/torque sensor (follower)

`lib/ft_barrett.h` reads the sensor every cycle without waiting for it;
`lib/ft_core.h` and `lib/ft_systems.h` turn the reading into joint torques:

    W      = sign * rot * (reading - reading_at_zero) - (weight_now - weight_at_zero)
    tau_ft = J_tool(q)^T W

* `weight` is the gripper's, from `ft_tool.conf` (written by `wam ft-cal`).
  The zero is taken at the link pose and again by `wam ft-zero`.
* `W` is limited to 60 N and 6 N m, to 2000 N/s and 200 N m/s, and low-passed
  at 40 Hz.
* With `--ft arm` or `--ft all` the external torque the follower sends for
  J1-J4 is `(1 - use) * ext - tau_ft`. `use` is 1 while the sensor answers and
  falls to 0 within 0.1 s if it stops, back to the model's estimate. The
  leader's force channel then carries what touches the gripper, not the
  follower's friction or model error.
* With `--ft all` the packet's three wrist slots carry `-tau_ft` for J5-J7.
  The leader applies them to its wrist (`lib/leader_wam8g.h`):

      tau_wrist = -g_w * deadzone(lowpass_15Hz(sign * ext_wrist), 0.03 N m),  within --wrist-limit

  with the position map's signs. `g_w` is `--wrist-force` or the key `w`.
  `--wrist-limit` (0.8 N m unless set) bounds the wrist's force channel, the
  hit's twist and the contact transient together. A damper on each wrist
  joint above 5 Hz (`--wrist-damping`) keeps the channel from feeding back the
  gripper's own inertia late.

The follower itself still uses the leader's model-based `ext` in its own `u`.

### Contacts

The follower marks contacts from the sensor (`ft_core::ContactSignals`:
`--contact-onset`, `--contact-onset-fast`, `--contact-grow`) and sends a
contact level, 0 in free motion to 1 in a firm contact. Each option below is
off unless set; `workspace/wam_settings.sh` has the values in use.

* **Stiffer in contact** (`--contact-gain f` on both arms, key `k`): kp and kd
  of J1-J4 times up to `f` with the contact level (`lib/contact_gains.h`).
  Raised on both arms alike the force scale stays and the stiffness goes with
  the factor. `--contact-gain-kd` gives kd its own factor: with both doubled
  the two arms hum at 50-57 Hz in a firm contact, and kd x1.2 avoids that.
  `--contact-gain-wrist` raises kp alone of the wrists.
* **Contact transient** (`leader_wam8g --contact-pulse`, key `o`): at each
  marked contact J6-J8 play a short decaying burst sized by the approach
  speed (`lib/contact_pulse.h`), at least `--contact-pulse-least`.
* **A hit let through** (`follower --hit-through`, key `h`). The sensor's
  limits (60 N, 2000 N/s) and the leader's 35 Hz notch suit a held contact but
  delay a hit: a tap is 68 N within one or two cycles and over in 6 to 8 ms.
  At a marked contact a gate opens for `--hit-window` ms and the follower
  adds a copy of the wrench with wide limits, while the leader leaves its
  notch out. `--hit-wrist` does the same for the wrist's twist,
  `--ft-accel-hold` stops the accelerometer's clipped readings from entering
  the inertia term, and `--hit-inertia` adds the gripper's own stop.
* **Vibration** (`follower --vibration`, `leader_wam8g --wrist-vibration g`,
  keys `v` and `V`). The sensor's raw force above 80 Hz, behind a gate, is
  played on the leader's J6-J8, so a contact's first instants and a slide are
  felt. g = 1 is the handle's lever. The leader switches it off by itself if
  its output sustains itself. `--wrist-vibration-axial` shares the part along
  the gripper's axis between J6, J7 and J8.

### The feed guard

Both force channels answer late. Against something rigid or ringing in the
gripper a channel is a stiff spring that answers late and can feed a swing
(a held pipe ran the leader's J7 to 7.7 rad/s rms at 11.7 Hz).
`lib/feed_guard.h` measures, joint by joint, the energy the channel's
alternating torque puts into the joint's alternating motion, apart for each
direction of motion:

1. Damping (`--feed-damping arm,wrist`, key `G`): after three fed half swings
   the joint is damped by 1.5 times the negative damping the channel shows, up
   to what its velocity loop takes. The force is not touched.
2. If the swing still grows (`--feed-guard arm,wrist`): the channel's part
   faster than 0.3 Hz is held back on that joint for a while and then comes
   back. A steady push or a carried load is never held back.

`--feed-damping-floor` (key `D`) damps J7 from the first touch while in
contact, before any swing shows; `--feed-damping-most` bounds each wrist
joint's damping below where its own loop would ring.

### The operator's arm carried

The operator's forearm is strapped along the leader's forearm link.
`leader_wam8g --arm-support n` (key `s`) puts n newtons upward on a point of
the operator's forearm, as torques on J2-J4 (`lib/arm_support.h`). With the
shoulder still, one such force carries the arm's weight at both the elbow
and the shoulder in every pose: 20 to 30 N about 0.16 m from the elbow.
`--arm-support-elbow` says how far past the WAM's elbow the operator's elbow
sits along the forearm link. The force is kept out of the external-torque
estimate, so it is not sent to the follower as a push. It comes in at 10 N/s
while linked and fades above 0.3 m/s of rise. It does not turn itself off:
with no arm on it, it lifts the arm, so switch it off before taking the arm
out. `--arm-support-button 1` puts it on the navigation controller's circle:
a tap turns it on and adds to it, holding it turns it off.

### The follower's J7 on the stick

`follower --j7-stick v` gives the follower's J7 to the navigation controller's
stick (v rad/s at full stick; the gripper then opens and closes on the
triggers). `--j7-wrist s` adds the leader's J8 on top of it, low-passed, for a
fine turn.

### Wrist load scaling

The wrists are coupled joint to joint, so a load on the gripper reaches the
leader as a wrist torque. Two things make that torque wrong for the hand:

* The grasp point is 0.21 m out from the follower's wrist centre along its
  tool axis (the axis of J7), and the handle 0.07 m out from the leader's. A
  force at the grasp point loads the follower's J6 over the whole lever, J5
  over the lever times the sine of J6, and J7 not at all. The handle sits the
  same way on the leader's J7 and J6, so the same force should turn each of
  them with a third of the torque it puts on its partner.
* The coupling does not copy the load anyway. It copies what the follower's
  position controller pushes with: here about 0.65 of the sensor's torque on
  J6, more or less a friction band of about 0.3 N m depending on the direction
  the load was last moved in. The 0.65 is not friction; it looks like a
  difference between the arm's torque unit and the sensor's, and should be
  measured with a known weight on any other pair of arms.

With `leader_wam8g --hand-reflect a` (key `h`, 0 to 1) the leader's J6 and J7
get

    c = a * lowpass_1Hz( k * dz(tau_sensed) - tau_delivered )

held within 0.5 N m + |tau_sensed|, and 3 N m. `dz` is a 0.15 N m deadzone.

`tau_sensed` is the follower's measured wrist torque mapped to the joint,
`k` is handle lever / grasp lever (`--hand-lever`, `--grasp-lever`), and
`tau_delivered` is what this joint's position controller and wrist force
channel apply. At `a = 1` the wrist settles on `k * tau_sensed`: a carried
weight is felt as its force at the handle, whatever the follower's friction
does. Above 1 Hz the coupling acts as before, so a contact starts as stiff as
it did and then settles to the scaled force (`lib/hand_reflect.h`).

Below 1 Hz the leader's wrist no longer feels the position error, so it is
a force source there. The deadzone keeps a small offset of the sensor from
pushing a wrist that nobody holds, against which only the leader's own wrist
friction would act. The bound keeps the position error felt when the
follower's wrist is stopped by something the sensor does not see (a joint
stop, the wrist housing): all but 0.5 N m of the coupling's pull remains.
Both come from a closed-loop simulation of the wrist pair, which also found
no hunting against the follower's stiction with the wrist force gain at 0.2
or below. Keep a hand on the handle while the scaling is on.

It needs the follower's `--ft wrist` or `all` and fades out with the sensor.
J8 is not changed: its partner is the follower's J7, which turns about the
tool axis, where the grasp point's force has no lever. With nothing measured,
the follower's wrist drag is also taken out of the leader's wrist below 1 Hz.
Off by default.

`--grasp-lever` is the lever as the sensor sees it, which need not be a
ruler's: how far the sensor's measuring origin lies beyond the tool plate is
not calibrated (`ft_tool_cal.py --origin-z`). `scripts/grasp_lever.py` reads
it from a follower recording in which the load is held level and still for a
few seconds. In recordings here, loads of 8 N and more acted 0.16 to 0.17 m
from the wrist centre where a ruler gives 0.21 m.

Replayed on those recordings with the follower's J6 loaded by more than
1 N m, leader J7's torque in the load's direction (median, N m) against the
measured force acting at the handle:

| | plain coupling | force at the handle | scaled, lever 0.165 | scaled, lever 0.21 |
| --- | --- | --- | --- | --- |
| raising the load | 1.61 | 0.86 | 0.94 | 0.76 |
| lowering it | 0.91 | 0.84 | 0.76 | 0.61 |
| holding it still | 0.94 | 0.71 | 0.68 | 0.54 |

Raising a load, the follower's wrist friction adds to it and the coupling
copies the sum, about twice the torque the hand should feel.

A moment about the grasp point (a twist with no force) is scaled like the
rest. Scaling only the force's share and passing the moment in full was tried
on recordings and not kept. It depends on the lever being exact: with the
grasp lever set longer than the sensor's, part of a carried weight counts as
an opposing moment and the hand is left with too little, and a contact nearer
the wrist than grasp lever minus handle lever arrives reversed. It needs the
sensor's origin calibrated first.

## 6. Dynamics compensation (`dyn - grav`)

* Cable model: gravity, Coriolis, viscous friction and offsets, plus a share
  of the friction elements (`--ff-friction`) and of the inertial torque
  (`--ff-inertia`). The key `m` changes both shares live
  (`lib/cable_drive_dynamics.h`). The estimate of section 4 always uses the
  whole model. Only these shares are fed forward, because feeding all of the
  friction or a filtered inertia forward feeds the arm's own motion back. Keep
  the friction share at 0.5 or below.
* Legacy model: the model's torque as in section 4.
* Leader J6: a friction feedforward `nm * tanh(dq / 0.05 rad/s)` for its
  bearing drag (`--j6-friction nm`).

## 7. Typical options

A plain start, without the contact options:

    leader_wam8g --law u4 --force-gain 0.4 --force-notch 35 --wrist --j6-friction 0.20 \
                 --model cable --ff-friction 0.2 --ki-scale 0 --reference age
    follower     --sync wam8g --law u4 --force-gain 0.4 --force-notch 35 \
                 --ft all --ft-tool config/follower-slax-skid-ft/ft_tool.conf \
                 --ki-scale 0 --reference age --model cable --ff-friction 0.4 --ff-inertia 0.25

`workspace/wam_settings.sh` holds the full set in use (force gains 0.8 and
0.7 with `--estimator matched` and the options of section 5) and
`workspace/wam` starts both programs. `leader_wam8g --help` and
`follower --help` list every option.

## 8. What comes from libbarrett

The 500 Hz loop, CAN communication, the joint PID of section 2, gravity
compensation, kinematics and the safety system. The follower uses the standard
libbarrett; the leader uses a CANopen build of libbarrett 3.0 with support for
the wam8g.

The PID step, from the library's `systems/detail/pid_controller-inl.h`:

    error = reference - feedback
    intError = saturate(intError + ki * T_s * error_1, intErrorLimit)
    controlSignal = saturate(kp * error + intError + kd * (error - error_1) / T_s, controlSignalLimit)
    error_1 = error

The programs set its reference with `wam.trackReferenceSignal(...)` and add
`u` with `connect(wamJPOutput, wam.input)`.

## 9. Limits of joint-to-joint reflection

Joint torques are copied joint for joint between two arms that differ beyond
the elbow. A force on the gripper therefore does not reach the operator as one
force at the hand, and part of it acts along the leader's elbow swivel.

The same holds for the wrist: a load at the follower's tool produces a wrist
torque of weight times the tool's length, and the operator holds that torque
on a much shorter handle, so a carried weight feels too heavy. The wrist load
scaling of section 5 corrects the wrist's share when the force/torque sensor
is in use.
