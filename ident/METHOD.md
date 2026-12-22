# How the model and the fit work

## Model

    tau = W(q, dq, ddq) beta            rigid body, 22 base parameters
        + TM^T diag(I) TM ddq           motor rotors
        + TM^T f(TM q) + f_J2,J3(q)     cable friction
        + TM^T diag(v) TM dq            viscous friction at the motors
        + offset + tilt                 constant per joint; base not level

for J1-J4. `TM` maps joint angles to motor angles. Motors 2 and 3 drive J2 and
J3 together through the cable differential, so the friction sits at the motors,
with a second set on J2 and J3. The wrist's weight comes from the gravity
calibration and is taken off before the fit.

After a turn, the friction of a cable drive rises with how far the motor has
moved, not with how fast. Each friction element is a spring in series with a
slider: `z <- clamp(z + dx, -delta, delta)`, force `w z / delta`. The slip
distances `delta` are fixed (5 to 170 encoder counts), so the model is linear in
the forces `w`. The controller's version is `src/lib/cable_drive_model.h`.

## Fit

One convex program (`cable_ident/ident.py`, solved with Clarabel): least squares
on the torque, with

* link inertias that are physically possible (Wensing et al.), links 1-3 kept
  near the CAD model (Lee et al.);
* friction forces, viscous friction and rotor inertias not negative;
* a small cost on the difference between neighbouring friction forces.

Velocity and acceleration are computed as the controller computes them. Torque
and model are both filtered at 10 Hz.

## What each recording contributes

| Recording | Used for |
| --- | --- |
| Fast excitation | all four joints: inertia, gravity over the workspace, tilt |
| Slow sweep of one joint | that joint only. A joint that stands still holds an unknown friction load |
| Slow sweep of motor 2 or 3 | the torque of that motor, freed of a constant and a slope, so it sets friction and not gravity |

Every sample counts the same, so more slow runs weigh more against the fast
ones.

Recordings from before a zero or gravity calibration have other joint offsets
and must not be mixed in.

## Checks

* `python tests/test_runs.py`: which recordings a fit takes.
* `python -m cable_ident testvectors ARM FOLDER`: the installed model's torques
  as Python computes them, to compare with the C++ model. The vectors in
  `test/data` belong to fixed models and do not change with a new fit.

## References

* P. M. Wensing, S. Kim, J.-J. E. Slotine. Linear matrix inequalities for
  physically consistent inertial parameter identification. IEEE RA-L, 2018.
* T. Lee, P. M. Wensing, F. C. Park. Geometric robot dynamic identification: a
  convex programming approach. IEEE T-RO, 2020.
* C. D. Sousa, R. Cortesão. Physical feasibility of robot base inertial
  parameter identification: a linear matrix inequality approach. IJRR, 2014.
